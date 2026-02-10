#ifndef DDSM115_ROS2_DRIVER__VISIBILITY_CONTROL_H_
#define DDSM115_ROS2_DRIVER__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define DDSM115_ROS2_DRIVER_EXPORT __attribute__((dllexport))
#define DDSM115_ROS2_DRIVER_IMPORT __attribute__((dllimport))
#else
#define DDSM115_ROS2_DRIVER_EXPORT __declspec(dllexport)
#define DDSM115_ROS2_DRIVER_IMPORT __declspec(dllimport)
#endif
#ifdef DDSM115_ROS2_DRIVER_BUILDING_LIBRARY
#define DDSM115_ROS2_DRIVER_PUBLIC DDSM115_ROS2_DRIVER_EXPORT
#else
#define DDSM115_ROS2_DRIVER_PUBLIC DDSM115_ROS2_DRIVER_IMPORT
#endif
#define DDSM115_ROS2_DRIVER_LOCAL
#else
#define DDSM115_ROS2_DRIVER_EXPORT __attribute__((visibility("default")))
#define DDSM115_ROS2_DRIVER_IMPORT
#if __GNUC__ >= 4
#define DDSM115_ROS2_DRIVER_PUBLIC __attribute__((visibility("default")))
#define DDSM115_ROS2_DRIVER_LOCAL __attribute__((visibility("hidden")))
#else
#define DDSM115_ROS2_DRIVER_PUBLIC
#define DDSM115_ROS2_DRIVER_LOCAL
#endif
#endif

#endif  // DDSM115_ROS2_DRIVER__VISIBILITY_CONTROL_H_
