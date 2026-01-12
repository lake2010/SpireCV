#include "sv2_video_saver.h"
#include <cmath>
#include <fstream>
#ifdef WITH_GSTREAMER
#include "writer_gstreamer_impl.h"
#endif
#ifdef WITH_FFMPEG
#include "x86_cuda/bs_video_saver.h"
#endif


namespace sv2 {


VideoWriter::VideoWriter()
{
#ifdef WITH_GSTREAMER
  this->_gstreamer_impl = new VideoWriterGstreamerImpl;
#endif
#ifdef WITH_FFMPEG
  this->_ffmpeg_impl = new BsVideoSaver;
#endif
}
VideoWriter::~VideoWriter()
{
}

bool VideoWriter::setupImpl(std::string file_name_)
{
  cv::Size img_sz = this->getSize();
  double fps = this->getFps();
  std::string file_path = this->getFilePath();

#ifdef WITH_GSTREAMER
  return this->_gstreamer_impl->gstreamerSetup(this, file_name_);
#endif
#ifdef WITH_FFMPEG
#if defined(PLATFORM_X86_CUDA)
  std::string enc = "h264_nvenc";
#elif defined(PLATFORM_X86_INTEL)
  std::string enc = "h264_vaapi";
#endif
  return this->_ffmpeg_impl->setup(file_path + file_name_ + ".avi", img_sz.width, img_sz.height, (int)fps, enc, 4);
#endif
  return false;
}

bool VideoWriter::isOpenedImpl()
{
#ifdef WITH_GSTREAMER
  return this->_gstreamer_impl->gstreamerIsOpened();
#endif
#ifdef WITH_FFMPEG
  return this->isRunning();
#endif
  return false;
}

void VideoWriter::writeImpl(cv::Mat img_)
{
#ifdef WITH_GSTREAMER
  this->_gstreamer_impl->gstreamerWrite(img_);
#endif
#ifdef WITH_FFMPEG
  this->_ffmpeg_impl->write(img_);
#endif
}

void VideoWriter::releaseImpl()
{
#ifdef WITH_GSTREAMER
  this->_gstreamer_impl->gstreamerRelease();
#endif
#ifdef WITH_FFMPEG
  this->_ffmpeg_impl->stop();
#endif
}

}

