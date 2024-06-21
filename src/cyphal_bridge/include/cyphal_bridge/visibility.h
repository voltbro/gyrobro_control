#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__

  #ifdef __GNUC__
    #define CYPHAL_BRIDGE_EXPORT __attribute__ ((dllexport))
    #define CYPHAL_BRIDGE_IMPORT __attribute__ ((dllimport))
  #else
    #define CYPHAL_BRIDGE_EXPORT __declspec(dllexport)
    #define CYPHAL_BRIDGE_IMPORT __declspec(dllimport)
  #endif

  #ifdef CYPHAL_BRIDGE_DLL
    #define CYPHAL_BRIDGE_PUBLIC CYPHAL_BRIDGE_EXPORT
  #else
    #define CYPHAL_BRIDGE_PUBLIC CYPHAL_BRIDGE_IMPORT
  #endif

  #define CYPHAL_BRIDGE_PUBLIC_TYPE CYPHAL_BRIDGE_PUBLIC

  #define CYPHAL_BRIDGE_LOCAL

#else

  #define CYPHAL_BRIDGE_EXPORT __attribute__ ((visibility("default")))
  #define CYPHAL_BRIDGE_IMPORT

  #if __GNUC__ >= 4
    #define CYPHAL_BRIDGE_PUBLIC __attribute__ ((visibility("default")))
    #define CYPHAL_BRIDGE_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define CYPHAL_BRIDGE_PUBLIC
    #define CYPHAL_BRIDGE_LOCAL
  #endif

  #define CYPHAL_BRIDGE_PUBLIC_TYPE
#endif

#ifdef __cplusplus
}
#endif
