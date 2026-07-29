/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026 Bob Lobllm
 *
 * Pipeline handler for the Ingenic T31 camera ISP.
 */

#include <map>
#include <memory>
#include <queue>
#include <set>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/t31-isp.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/t31_ipa_interface.h>
#include <libcamera/ipa/t31_ipa_proxy.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(T31)

namespace {

constexpr Size kT31FrameSize{ 1920, 1080 };
constexpr unsigned int kT31BufferCount = 4;

} /* namespace */

class PipelineHandlerT31;

class T31CameraData : public Camera::Private
{
public:
	T31CameraData(PipelineHandler *pipe, std::shared_ptr<MediaDevice> media)
		: Camera::Private(pipe), media_(std::move(media))
	{
	}

	void imageReady(FrameBuffer *buffer);
	void statsReady(FrameBuffer *buffer);
	void paramsReady(FrameBuffer *buffer);
	void paramsComputed(uint32_t frame, uint32_t statsBufferId,
			    uint32_t paramsBufferId, uint32_t bytesused);
	void metadataReady(uint32_t frame, const ControlList &metadata);

	std::shared_ptr<MediaDevice> media_;
	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2Subdevice> csi_;
	std::unique_ptr<V4L2Subdevice> isp_;
	std::unique_ptr<V4L2VideoDevice> video_;
	std::unique_ptr<V4L2VideoDevice> stats_;
	std::unique_ptr<V4L2VideoDevice> params_;
	std::unique_ptr<ipa::t31::IPAProxyT31> ipa_;
	ControlInfoMap ipaControls_;
	Stream stream_;

	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<IPABuffer> ipaBuffers_;
	std::queue<FrameBuffer *> availableParams_;
	std::map<uint32_t, FrameBuffer *> pendingStats_;
	std::map<uint32_t, FrameBuffer *> pendingParams_;
	std::map<uint32_t, Request *> pendingRequests_;
	std::map<uint32_t, ControlList> metadata_;
	bool running_ = false;
};

class T31CameraConfiguration : public CameraConfiguration
{
public:
	Status validate() override
	{
		Status status = Valid;

		if (config_.empty())
			return Invalid;
		if (orientation != Orientation::Rotate0) {
			orientation = Orientation::Rotate0;
			status = Adjusted;
		}
		if (config_.size() > 1) {
			config_.resize(1);
			status = Adjusted;
		}

		StreamConfiguration &cfg = config_[0];
		if (cfg.pixelFormat != formats::NV12) {
			cfg.pixelFormat = formats::NV12;
			status = Adjusted;
		}
		if (cfg.size != kT31FrameSize) {
			cfg.size = kT31FrameSize;
			status = Adjusted;
		}
		if (cfg.colorSpace != ColorSpace::Sycc) {
			cfg.colorSpace = ColorSpace::Sycc;
			status = Adjusted;
		}
		if (cfg.bufferCount < 3) {
			cfg.bufferCount = 3;
			status = Adjusted;
		}
		cfg.stride = kT31FrameSize.width;
		cfg.frameSize = kT31FrameSize.width * 1088 * 3 / 2;
		return status;
	}
};

class PipelineHandlerT31 : public PipelineHandler
{
public:
	PipelineHandlerT31(CameraManager *manager)
		: PipelineHandler(manager)
	{
	}

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;
	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;
	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;
	int queueRequestDevice(Camera *camera, Request *request) override;
	bool match(DeviceEnumerator *enumerator) override;

	T31CameraData *cameraData(Camera *camera)
	{
		return static_cast<T31CameraData *>(camera->_d());
	}

	int allocateInternalBuffers(T31CameraData *data);
	void freeInternalBuffers(T31CameraData *data);
	void completeImage(T31CameraData *data, FrameBuffer *buffer);

	Camera *activeCamera_ = nullptr;
};

std::unique_ptr<CameraConfiguration>
PipelineHandlerT31::generateConfiguration([[maybe_unused]] Camera *camera,
					  Span<const StreamRole> roles)
{
	auto config = std::make_unique<T31CameraConfiguration>();

	if (roles.empty())
		return config;

	std::map<PixelFormat, std::vector<SizeRange>> formatsMap{
		{ formats::NV12, { SizeRange(kT31FrameSize) } },
	};
	StreamConfiguration cfg(formatsMap);
	cfg.pixelFormat = formats::NV12;
	cfg.size = kT31FrameSize;
	cfg.colorSpace = ColorSpace::Sycc;
	cfg.bufferCount = kT31BufferCount;
	config->addConfiguration(cfg);
	config->validate();
	return config;
}

int PipelineHandlerT31::configure(Camera *camera, CameraConfiguration *config)
{
	T31CameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);
	V4L2SubdeviceFormat subdevFormat{};
	V4L2DeviceFormat videoFormat{};
	IPACameraSensorInfo sensorInfo{};
	std::map<unsigned int, IPAStream> streamConfig;
	int ret;

	subdevFormat.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	subdevFormat.size = kT31FrameSize;
	ret = data->sensor_->setFormat(&subdevFormat);
	if (ret)
		return ret;
	ret = data->csi_->setFormat(0, &subdevFormat);
	if (ret)
		return ret;
	ret = data->csi_->setFormat(1, &subdevFormat);
	if (ret)
		return ret;
	ret = data->isp_->setFormat(0, &subdevFormat);
	if (ret)
		return ret;
	ret = data->isp_->setFormat(1, &subdevFormat);
	if (ret)
		return ret;

	videoFormat.fourcc = data->video_->toV4L2PixelFormat(formats::NV12);
	videoFormat.size = kT31FrameSize;
	videoFormat.colorSpace = ColorSpace::Sycc;
	ret = data->video_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.fourcc != data->video_->toV4L2PixelFormat(formats::NV12) ||
	    videoFormat.size != kT31FrameSize)
		return -EINVAL;

	videoFormat = {};
	videoFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_T31_STATS);
	ret = data->stats_->setFormat(&videoFormat);
	if (ret)
		return ret;
	videoFormat = {};
	videoFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_T31_PARAMS);
	ret = data->params_->setFormat(&videoFormat);
	if (ret)
		return ret;

	cfg.setStream(&data->stream_);
	ret = data->sensor_->sensorInfo(&sensorInfo);
	if (ret)
		return ret;
	streamConfig.emplace(0, IPAStream(cfg.pixelFormat, cfg.size));
	ipa::t31::IPAConfigInfo ipaConfig{ sensorInfo, data->sensor_->controls() };
	ret = data->ipa_->configure(ipaConfig, streamConfig, &data->ipaControls_);
	if (ret)
		return ret;
	data->controlInfo_ = data->ipaControls_;
	return 0;
}

int PipelineHandlerT31::exportFrameBuffers(Camera *camera, Stream *stream,
					   std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	T31CameraData *data = cameraData(camera);

	if (stream != &data->stream_)
		return -EINVAL;
	return data->video_->exportBuffers(stream->configuration().bufferCount,
					   buffers);
}

int PipelineHandlerT31::allocateInternalBuffers(T31CameraData *data)
{
	unsigned int id = 1;
	int ret = data->stats_->allocateBuffers(kT31BufferCount,
						&data->statsBuffers_);
	if (ret < 0)
		return ret;
	ret = data->params_->allocateBuffers(kT31BufferCount,
					     &data->paramsBuffers_);
	if (ret < 0) {
		data->statsBuffers_.clear();
		data->stats_->releaseBuffers();
		return ret;
	}

	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_) {
		Span<const FrameBuffer::Plane> planes = buffer->planes();
		buffer->setCookie(id++);
		data->ipaBuffers_.emplace_back(buffer->cookie(),
					       std::vector<FrameBuffer::Plane>{ planes.begin(), planes.end() });
	}
	for (const std::unique_ptr<FrameBuffer> &buffer : data->paramsBuffers_) {
		Span<const FrameBuffer::Plane> planes = buffer->planes();
		buffer->setCookie(id++);
		data->ipaBuffers_.emplace_back(buffer->cookie(),
					       std::vector<FrameBuffer::Plane>{ planes.begin(), planes.end() });
		data->availableParams_.push(buffer.get());
	}
	data->ipa_->mapBuffers(data->ipaBuffers_);
	return 0;
}

void PipelineHandlerT31::freeInternalBuffers(T31CameraData *data)
{
	std::vector<unsigned int> ids;
	for (const IPABuffer &buffer : data->ipaBuffers_)
		ids.push_back(buffer.id);
	data->ipa_->unmapBuffers(ids);
	data->ipaBuffers_.clear();
	while (!data->availableParams_.empty())
		data->availableParams_.pop();
	data->pendingParams_.clear();
	data->pendingStats_.clear();
	data->statsBuffers_.clear();
	data->paramsBuffers_.clear();
	data->stats_->releaseBuffers();
	data->params_->releaseBuffers();
}

int PipelineHandlerT31::start(Camera *camera, const ControlList *controls)
{
	T31CameraData *data = cameraData(camera);
	utils::ScopeExitActions cleanup;
	uint32_t bytesused = 0;
	int ret;

	ret = data->video_->importBuffers(data->stream_.configuration().bufferCount);
	if (ret < 0)
		return ret;
	cleanup += [&]() { data->video_->releaseBuffers(); };
	ret = allocateInternalBuffers(data);
	if (ret)
		return ret;
	cleanup += [&]() { freeInternalBuffers(data); };
	ret = data->ipa_->start();
	if (ret)
		return ret;
	cleanup += [&]() { data->ipa_->stop(); };
	if (controls)
		data->ipa_->queueRequest(0, *controls);

	if (data->availableParams_.empty())
		return -ENOBUFS;
	FrameBuffer *initial = data->availableParams_.front();
	data->availableParams_.pop();
	ret = data->ipa_->fillParams(0, initial->cookie(), true, &bytesused);
	if (ret || bytesused != sizeof(struct t31_isp_params))
		return ret ? ret : -EINVAL;
	initial->_d()->metadata().planes()[0].bytesused = bytesused;
	ret = data->params_->queueBuffer(initial);
	if (ret)
		return ret;
	data->pendingParams_[initial->cookie()] = initial;

	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_) {
		ret = data->stats_->queueBuffer(buffer.get());
		if (ret)
			return ret;
	}
	ret = data->params_->streamOn();
	if (ret)
		return ret;
	cleanup += [&]() { data->params_->streamOff(); };
	ret = data->stats_->streamOn();
	if (ret)
		return ret;
	cleanup += [&]() { data->stats_->streamOff(); };
	ret = data->video_->streamOn();
	if (ret)
		return ret;
	cleanup += [&]() { data->video_->streamOff(); };

	activeCamera_ = camera;
	data->running_ = true;
	cleanup.release();
	return 0;
}

void PipelineHandlerT31::stopDevice(Camera *camera)
{
	T31CameraData *data = cameraData(camera);

	activeCamera_ = nullptr;
	data->running_ = false;
	data->video_->streamOff();
	data->stats_->streamOff();
	data->params_->streamOff();
	data->ipa_->stop();
	for (const auto &[sequence, request] : data->pendingRequests_)
		completeRequest(request);
	data->pendingRequests_.clear();
	data->metadata_.clear();
	freeInternalBuffers(data);
	data->video_->releaseBuffers();
}

int PipelineHandlerT31::queueRequestDevice(Camera *camera, Request *request)
{
	T31CameraData *data = cameraData(camera);
	FrameBuffer *buffer = request->findBuffer(&data->stream_);

	if (!buffer)
		return -ENOENT;
	data->ipa_->queueRequest(request->sequence(), request->controls());
	return data->video_->queueBuffer(buffer);
}

bool PipelineHandlerT31::match(DeviceEnumerator *enumerator)
{
	DeviceMatch match("t31-camera");
	match.add("t31-csi2");
	match.add("t31-isp");
	match.add("t31-mainpath");
	match.add("t31-isp-stats");
	match.add("t31-isp-params");

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, match);
	if (!media)
		return false;
	auto data = std::make_unique<T31CameraData>(this, media);

	std::vector<MediaEntity *> sensors = media->locateEntities(MEDIA_ENT_F_CAM_SENSOR);
	if (sensors.size() != 1)
		return false;
	data->sensor_ = CameraSensorFactoryBase::create(sensors[0]);
	if (!data->sensor_)
		return false;
	data->csi_ = V4L2Subdevice::fromEntityName(media.get(), "t31-csi2");
	data->isp_ = V4L2Subdevice::fromEntityName(media.get(), "t31-isp");
	data->video_ = V4L2VideoDevice::fromEntityName(media.get(), "t31-mainpath");
	data->stats_ = V4L2VideoDevice::fromEntityName(media.get(), "t31-isp-stats");
	data->params_ = V4L2VideoDevice::fromEntityName(media.get(), "t31-isp-params");
	if (!data->csi_ || !data->isp_ || !data->video_ || !data->stats_ ||
	    !data->params_)
		return false;
	if (data->csi_->open() < 0 || data->isp_->open() < 0 ||
	    data->video_->open() < 0 || data->stats_->open() < 0 ||
	    data->params_->open() < 0)
		return false;

	data->video_->bufferReady.connect(data.get(), &T31CameraData::imageReady);
	data->stats_->bufferReady.connect(data.get(), &T31CameraData::statsReady);
	data->params_->bufferReady.connect(data.get(), &T31CameraData::paramsReady);
	data->ipa_ = createIPA<ipa::t31::IPAProxyT31>(1, 1);
	if (!data->ipa_)
		return false;
	data->ipa_->paramsComputed.connect(data.get(), &T31CameraData::paramsComputed);
	data->ipa_->metadataReady.connect(data.get(), &T31CameraData::metadataReady);

	IPACameraSensorInfo sensorInfo{};
	if (data->sensor_->sensorInfo(&sensorInfo))
		return false;
	std::string tuning = data->ipa_->configurationFile(data->sensor_->model() + ".conf");
	if (data->ipa_->init({ tuning, data->sensor_->model() }, sensorInfo,
			     data->sensor_->controls(), &data->ipaControls_) < 0)
		return false;
	data->properties_ = data->sensor_->properties();
	data->controlInfo_ = data->ipaControls_;

	std::set<Stream *> streams{ &data->stream_ };
	std::shared_ptr<Camera> camera =
		Camera::create(std::move(data), sensors[0]->name(), streams);
	registerCamera(std::move(camera));
	return true;
}

void T31CameraData::imageReady(FrameBuffer *buffer)
{
	PipelineHandlerT31 *pipeline = static_cast<PipelineHandlerT31 *>(pipe());
	Request *request = buffer->request();

	if (buffer->metadata().status == FrameMetadata::FrameCancelled) {
		pipeline->completeBuffer(request, buffer);
		pipeline->completeRequest(request);
		return;
	}

	uint32_t sequence = buffer->metadata().sequence;
	request->_d()->metadata().set(controls::SensorTimestamp,
				      buffer->metadata().timestamp);
	pipeline->completeBuffer(request, buffer);
	auto found = metadata_.find(sequence);
	if (found == metadata_.end()) {
		pendingRequests_[sequence] = request;
		return;
	}
	request->_d()->metadata().merge(found->second);
	metadata_.erase(found);
	pipeline->completeRequest(request);
}

void T31CameraData::statsReady(FrameBuffer *buffer)
{
	if (buffer->metadata().status == FrameMetadata::FrameCancelled)
		return;
	if (availableParams_.empty()) {
		stats_->queueBuffer(buffer);
		return;
	}

	FrameBuffer *params = availableParams_.front();
	availableParams_.pop();
	pendingStats_[buffer->cookie()] = buffer;
	pendingParams_[params->cookie()] = params;
	ipa_->processStats(buffer->metadata().sequence, buffer->cookie(),
			   params->cookie());
}

void T31CameraData::paramsComputed([[maybe_unused]] uint32_t frame,
				   uint32_t statsBufferId,
				   uint32_t paramsBufferId, uint32_t bytesused)
{
	auto stats = pendingStats_.find(statsBufferId);
	if (stats != pendingStats_.end()) {
		FrameBuffer *buffer = stats->second;

		pendingStats_.erase(stats);
		if (running_ && stats_->queueBuffer(buffer) < 0)
			LOG(T31, Error) << "Failed to recycle statistics buffer "
					<< statsBufferId;
	}

	auto found = pendingParams_.find(paramsBufferId);
	if (found == pendingParams_.end())
		return;
	FrameBuffer *buffer = found->second;
	pendingParams_.erase(found);
	if (!bytesused) {
		availableParams_.push(buffer);
		return;
	}
	buffer->_d()->metadata().planes()[0].bytesused = bytesused;
	if (params_->queueBuffer(buffer) < 0)
		availableParams_.push(buffer);
	else
		pendingParams_[paramsBufferId] = buffer;
}

void T31CameraData::paramsReady(FrameBuffer *buffer)
{
	pendingParams_.erase(buffer->cookie());
	availableParams_.push(buffer);
}

void T31CameraData::metadataReady(uint32_t frame, const ControlList &metadata)
{
	PipelineHandlerT31 *pipeline = static_cast<PipelineHandlerT31 *>(pipe());
	auto found = pendingRequests_.find(frame);
	if (found == pendingRequests_.end()) {
		metadata_[frame] = metadata;
		return;
	}
	Request *request = found->second;
	pendingRequests_.erase(found);
	request->_d()->metadata().merge(metadata);
	pipeline->completeRequest(request);
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerT31, "t31")

} /* namespace libcamera */
