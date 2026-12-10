#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define HandoverRobogamiController_DLLIMPORT __declspec(dllimport)
#  define HandoverRobogamiController_DLLEXPORT __declspec(dllexport)
#  define HandoverRobogamiController_DLLLOCAL
#else
// On Linux, for GCC >= 4, tag symbols using GCC extension.
#  if __GNUC__ >= 4
#    define HandoverRobogamiController_DLLIMPORT __attribute__((visibility("default")))
#    define HandoverRobogamiController_DLLEXPORT __attribute__((visibility("default")))
#    define HandoverRobogamiController_DLLLOCAL __attribute__((visibility("hidden")))
#  else
// Otherwise (GCC < 4 or another compiler is used), export everything.
#    define HandoverRobogamiController_DLLIMPORT
#    define HandoverRobogamiController_DLLEXPORT
#    define HandoverRobogamiController_DLLLOCAL
#  endif // __GNUC__ >= 4
#endif // defined _WIN32 || defined __CYGWIN__

#ifdef HandoverRobogamiController_STATIC
// If one is using the library statically, get rid of
// extra information.
#  define HandoverRobogamiController_DLLAPI
#  define HandoverRobogamiController_LOCAL
#else
// Depending on whether one is building or using the
// library define DLLAPI to import or export.
#  ifdef HandoverRobogamiController_EXPORTS
#    define HandoverRobogamiController_DLLAPI HandoverRobogamiController_DLLEXPORT
#  else
#    define HandoverRobogamiController_DLLAPI HandoverRobogamiController_DLLIMPORT
#  endif // HandoverRobogamiController_EXPORTS
#  define HandoverRobogamiController_LOCAL HandoverRobogamiController_DLLLOCAL
#endif // HandoverRobogamiController_STATIC
