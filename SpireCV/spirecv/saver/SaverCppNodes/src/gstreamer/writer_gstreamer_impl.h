#ifndef __SV2_WRITER_GSTREAMER_IMPL__
#define __SV2_WRITER_GSTREAMER_IMPL__

#include "sv2_video_base.h"
#include <opencv2/opencv.hpp>
#include <string>
#include <chrono>


namespace sv2 {

class VideoWriterGstreamerImpl
{
public:
  VideoWriterGstreamerImpl();
  ~VideoWriterGstreamerImpl();

  bool gstreamerSetup(VideoWriterBase* base_, std::string file_name_);
  bool gstreamerIsOpened();
  void gstreamerWrite(cv::Mat img_);
  void gstreamerRelease();
  
  std::string _file_path;
  double _fps;
  cv::Size _image_size;

#ifdef WITH_GSTREAMER
  cv::VideoWriter _writer;
#endif
};


}
#endif
