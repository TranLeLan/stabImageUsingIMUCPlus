 #ifndef IMUREADING_HPP
 #define IMUREADING_HPP
 #include <cstdint>
 #include <opencv2/opencv.hpp>
 #include <vector>
using namespace std;
 class IMUReading {
 public:
     float roll;
     float pitch;
     float yaw;
     float detalYaw;
	 vector <float> yawBufferFilter;
	 float yawFiltered;
	 int windowSize=100;
     IMUReading() : roll(0), pitch(0), yaw(0), detalYaw(0), yawFiltered(0) {}

     // Đọc barcode giống MATLAB: lấy 32 bit cho mỗi hàng (roll/pitch/yaw)
     //static IMUReading fromBarcode(const cv::Mat& img
     void fromBarcode(const cv::Mat& img);
     vector<float> moveMeanTrailing(const std::vector<float>& A, int windowSize);
	 float mean(const std::vector<float>& A);
  };
 #endif