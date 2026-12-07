// LD_PRELOAD shim that makes livox_camera_calib nodes (lidar_camera_calib, lidar_camera_multi_calib) headless.
// Upstream code calls cv::namedWindow/resizeWindow/imshow/waitKey (incl. a
// blocking cv::waitKey() with no timeout) and ends with an endless
// "push enter to publish again" getchar() loop. This shim:
//  * turns the highgui window calls into no-ops,
//  * saves every imshow() frame as PNG into $LCC_OUT (default /tmp/lcc_out),
//  * makes getchar() exit the process (only reached after the result file is written).
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <map>
#include <unistd.h>
#include <dlfcn.h>

static std::string out_dir() {
  const char *d = getenv("LCC_OUT");
  return d ? std::string(d) : std::string("/tmp/lcc_out");
}

namespace cv {
void namedWindow(const String &, int) {}
void resizeWindow(const String &, int, int) {}
int waitKey(int) { return -1; }
void imshow(const String &winname, InputArray mat) {
  static std::map<std::string, int> counter;
  std::string name = winname;
  for (auto &c : name) if (c == ' ') c = '_';
  int n = counter[name]++;
  // keep the first and the latest frame of each window
  std::string fn = out_dir() + "/" + name + (n == 0 ? "_first" : "_last") + ".png";
  cv::imwrite(fn, mat);
}
}  // namespace cv

static void finish() {
  fprintf(stdout, "[shim] getchar() reached: calibration finished, exiting\n");
  fflush(stdout);
  _exit(0);
}
// getchar() is inlined to getc(stdin) by glibc headers at -O2, so interpose both.
extern "C" int getchar(void) { finish(); return EOF; }
extern "C" int getc(FILE *f) {
  if (f == stdin) finish();
  static int (*real)(FILE *) = (int (*)(FILE *))dlsym(RTLD_NEXT, "getc");
  return real(f);
}
