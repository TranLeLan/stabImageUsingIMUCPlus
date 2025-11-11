#include <opencv2/opencv.hpp>
#include <iostream>
#include "IMUReading.hpp"
#include "Quaternion.hpp"
#include "Matrix33.hpp"
#include <iomanip> // cần cho std::setprecision và std::fixed
//using namespace cv;
//using namespace std;
using namespace qlib;
int main() {
	// var and parameters
    IMUReading imuReading;
    // ============================== DAY CAM ===============================
    float width = 1280;
	float height = 720;
	float hFOV = 2.3 * 3.14 / 180.0;  
    
    // ============================= IR CAM ==============================
    /*
    float width = 960;
    float height = 720;
    float hFOV = 4.4 * 3.14 / 180.0; // 
    */
	float focalLength = width/(2*tan(hFOV/2)); // 
    float smoothingFactor = 0;
    int fps = 60;
    Matrix3x3 K({ {
    {focalLength, 0, width / 2},
    {0, focalLength, height / 2},
    {0, 0, 1}
    }});
	Quaternion qPrevious; //  quaternion ban dau
    Quaternion qTrajectory; // quaternion di chuyen
    // Openvideo to save stabilized video
    std::string outputPath = "E:/ProjectCPlusImageStablization/ImageStablization/Data/VideoDAYtilt4StabilizedCPlusSlerp.avi";
    cv::VideoWriter writer(
        outputPath,
        cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), // codec
        fps,                                         // frame rate
        cv::Size(width, height)          // size image
    );

    if (!writer.isOpened()) {
        std::cerr << "Không thể tạo file video đầu ra!" << std::endl;
        return -1;
    }
    // =============================== 
	// Openvideo to process
    std::string videoPath = "E:/ProjectCPlusImageStablization/ImageStablization/Data/VideoDAYtilt4Ori.avi"; // đường dẫn video của bạn
    cv::VideoCapture cap(videoPath);
    // Kiểm tra mở được không
    if (!cap.isOpened()) {
        std::cerr << "Không thể mở video: " << videoPath << std::endl;
        return -1;
    }
    // Đọc từng frame
    cv::Mat frame;
    cv::Mat stabFrame;
    Quaternion qSlerp(1,0,0,0); // quaternion unity
    int frameCount = 0;
    while (true) {
        cap >> frame;  // read frame
        if (frame.empty()) break;  // end video
        imuReading.fromBarcode(frame);
		EulerAngles eulerAngles(imuReading.roll, imuReading.pitch, imuReading.yawFiltered);
        if (frameCount == 0)
        {
            qPrevious = Quaternion::fromEuler(eulerAngles);
        }
        Quaternion qRotation = Quaternion::fromEuler(eulerAngles);

        Quaternion qPreviousInvert = qPrevious.inverse();
		std::cout << "Quaternion Previous Invert: " << std::endl;
		std::cout << qPreviousInvert.w <<"\t"<<qPreviousInvert.x<<"\t"<<qPreviousInvert.y<<"\t"<< qPreviousInvert.z<<std::endl;
        Quaternion qF2F = qPreviousInvert * qRotation;
        qTrajectory =  qTrajectory*qF2F ;
        // ============================== Apply slerp to smooth motion ==============================
        qSlerp = Quaternion::slerp(qSlerp,qTrajectory, smoothingFactor);
        Quaternion qNoise = qTrajectory*qSlerp.inverse();
        // ============================================================
        Matrix3x3 R_F2FCam = Matrix3x3(qNoise.toRotationMatrix());
        // ==============================
        Matrix3x3 R_F2FImg = K * R_F2FCam * K.inverse();
        //auto R_F2FImg=
        float denom = R_F2FImg.m[2][2]; // divide for the end of matrix
        std::cout << "R_F2FImg = " << std::endl;
        if (denom != 0.0f) { // tránh chia cho 0
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    R_F2FImg.m[i][j] /= denom;
                    std::cout << std::fixed << std::setprecision(6) << R_F2FImg.m[i][j] << "\t";
                }
                std::cout << std::endl;
            }
        }
        else {
            std::cerr << "Loi: Phan tu cuoi cung bang 0, khong the chia!" << std::endl;
        }
        cv::Mat M = (cv::Mat_<float>(2, 3) <<
            R_F2FImg.m[0][0], R_F2FImg.m[0][1], R_F2FImg.m[0][2],
            R_F2FImg.m[1][0], R_F2FImg.m[1][1], R_F2FImg.m[1][2]);
        std::cout << "Affine Matrix: " << endl;

        cv::warpAffine(frame, stabFrame, M, frame.size(), cv::WARP_INVERSE_MAP);
        // show and write video
        cv::imshow("Video Frame", stabFrame);
        writer.write(stabFrame);
        frameCount++;
		qPrevious = qRotation;
        // Ecs to exit
        char c = (char)cv::waitKey(30);
        if (c == 27) break; // 27 = ESC
    }
    cap.release();
    cv::destroyAllWindows();
    writer.release();
    return 0;
}