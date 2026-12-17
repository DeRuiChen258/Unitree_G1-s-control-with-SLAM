# CPU-only build of the existing audited algorithm. All artifacts remain here.
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(OpenSSL REQUIRED)
find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc features2d calib3d imgcodecs highgui)
execute_process(COMMAND "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/prepare_orb_compat.py"
  --source "${ORB_SOURCE}" --output "${CMAKE_CURRENT_BINARY_DIR}/orb_compat"
  COMMAND_ERROR_IS_FATAL ANY)
set(ORB_UNITS System.cc Tracking.cc LocalMapping.cc LoopClosing.cc ORBextractor.cc ORBmatcher.cc
  FrameDrawer.cc Converter.cc KeyFrame.cc Atlas.cc MapDrawer.cc Optimizer.cc
  KeyFrameDatabase.cc Sim3Solver.cc Viewer.cc ImuTypes.cc G2oTypes.cc CameraModels/Pinhole.cpp
  CameraModels/KannalaBrandt8.cpp OptimizableTypes.cpp MLPnPsolver.cpp GeometricTools.cc
  TwoViewReconstruction.cc Config.cc Settings.cc)
list(TRANSFORM ORB_UNITS PREPEND "${ORB_SOURCE}/src/")
add_library(visual_orb_cpu SHARED ${ORB_UNITS} "${CMAKE_CURRENT_BINARY_DIR}/orb_compat/Frame.cc"
  "${CMAKE_CURRENT_BINARY_DIR}/orb_compat/MapPoint.cc" "${CMAKE_CURRENT_BINARY_DIR}/orb_compat/Map.cc")
target_include_directories(visual_orb_cpu PUBLIC "${ORB_SOURCE}" "${ORB_SOURCE}/include"
  "${ORB_SOURCE}/include/CameraModels" "${ORB_SOURCE}/Thirdparty/Sophus"
  "${VISUAL_ORB_ROOT}/build/deps/include" ${OpenCV_INCLUDE_DIRS})
set_target_properties(visual_orb_cpu PROPERTIES CXX_STANDARD 11 CXX_STANDARD_REQUIRED ON)
target_compile_definitions(visual_orb_cpu PUBLIC COMPILEDWITHC11)
target_compile_options(visual_orb_cpu PRIVATE -march=native -Wno-deprecated-declarations)
target_link_options(visual_orb_cpu PRIVATE -Wl,-z,defs)
target_link_libraries(visual_orb_cpu PUBLIC Eigen3::Eigen ${OpenCV_LIBS}
  "${ORB_SOURCE}/Thirdparty/DBoW2/lib/libDBoW2.so"
  "${ORB_SOURCE}/Thirdparty/g2o/lib/libg2o.so"
  "${VISUAL_ORB_ROOT}/build/deps/lib/libpangolin.so"
  Boost::serialization OpenSSL::Crypto OpenGL::GL OpenGL::GLU GLEW::GLEW pthread)
