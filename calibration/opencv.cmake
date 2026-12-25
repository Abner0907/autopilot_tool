# ArUco moved from opencv_contrib to objdetect in OpenCV 4.7.
# The desktop parent may omit the tool, but standalone builds require it.
find_package(OpenCV 4.6 QUIET COMPONENTS core calib3d imgproc imgcodecs objdetect)
if(OpenCV_FOUND AND OpenCV_VERSION VERSION_LESS 4.7)
  find_package(OpenCV 4.6 QUIET COMPONENTS core calib3d imgproc imgcodecs aruco)
endif()
