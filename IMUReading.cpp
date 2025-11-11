 #include "IMUReading.hpp"
 #include <opencv2/opencv.hpp>
 #include <iostream>
 #include <cstdint>
 #include <iomanip>
 #include <vector>
 using namespace cv;


 void IMUReading::fromBarcode(const cv::Mat& img) {
     //IMUReading out;
     static float yawPrevious=0;
         //if (img.empty()) return out;

         cv::Mat gray;
         if (img.channels() == 3) cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
         else gray = img;

         const int square = 5;
         const int widthBarcode  = square * 32;   // 160
         const int heightBarcode = square * 3;   // 15

         //if (gray.cols < widthBarcode || gray.rows < heightBarcode) return out;

         const int startX = 2; // 0-based (MATLAB bắt đầu ở 3 -> index 2)
         auto readRowBits = [&](int row)->uint32_t {
             uint32_t val = 0;
             int bit = 31;
             for (int x = startX; x < widthBarcode && bit >= 0; x += square, --bit) {
                 uint8_t pix = gray.at<uint8_t>(row, x);
                 int b = (pix >= 128) ? 1 : 0;
                 val = val+(uint32_t(b) << bit);
             }
             return val;
         };

         uint32_t rollBits  = readRowBits(2);  // MATLAB b==3 -> index 2
         uint32_t pitchBits = readRowBits(7);  // b==8 -> index 7
         uint32_t yawBits   = readRowBits(12); // b==13 -> index 12

   //      memcpy(&out.roll, &rollBits, sizeof(out.roll));
		 //memcpy(&out.pitch, &pitchBits, sizeof(out.pitch));
		 //memcpy(&out.detalYaw, &yawBits, sizeof(out.detalYaw));
         memcpy(&this->roll, &rollBits, sizeof(this->roll));
         memcpy(&this->pitch, &pitchBits, sizeof(this->pitch));
         memcpy(&this->detalYaw, &yawBits, sizeof(this->detalYaw));

         this->yaw   = yawPrevious + detalYaw ;
         
		 // Apply moving average filter to yaw
         if (yawBufferFilter.size()>=windowSize) 
         {
             yawBufferFilter.erase(yawBufferFilter.begin());
		 }
		 yawBufferFilter.push_back(yaw);
         yawFiltered = yaw - mean(yawBufferFilter);

         yawPrevious = yaw;
         //return out;
 }
 std::vector<float> movmean_trailing(const std::vector<float>& A, int windowSize) {
     std::vector<float> B;
     B.reserve(A.size());

     double sum = 0.0;

     for (size_t i = 0; i < A.size(); ++i) {
         sum += A[i];  // thêm phần tử hiện tại

         // nếu vượt quá cửa sổ, trừ phần tử cũ nhất ra khỏi tổng
         if (i >= windowSize)
             sum -= A[i - windowSize];

         // số phần tử hiện có trong cửa sổ
         int count = (i + 1 < windowSize) ? (i + 1) : windowSize;
         B.push_back(sum / count);
     }

     return B;
 }
 // Hàm tính trung bình
 float IMUReading::mean(const std::vector<float>& v) {
     if (v.empty()) return 0.0; // tránh chia cho 0
     float sum = 0;
     for (float val : v) {
         sum += val;
	 }
     return sum / v.size();
 }