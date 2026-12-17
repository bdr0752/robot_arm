add_library(rmpp_app OBJECT app.c vofa.cpp)
target_include_directories(rmpp_app PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
