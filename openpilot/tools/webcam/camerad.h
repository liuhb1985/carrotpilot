#ifndef CAMERAD_HHH_
#define CAMERAD_HHH_

#include "common/util.h"
#include "camera.h"
#include <list>

class camerad {
protected:
  void camera_runner(VisionIpcServer &vipc_server, PubMaster &pm,
                     int segment_sec, double max_storage_gb);

public:
  void run();

private:
  std::list<CameraConfig> m_camera_configs;
  ExitHandler m_do_exit;          // 退出标志
  int m_width = 1920;
  int m_height = 1080;
  int m_fps = 20;
};

#endif
