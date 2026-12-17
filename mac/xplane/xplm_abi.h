#ifndef VRMIN_XPLM_ABI_H
#define VRMIN_XPLM_ABI_H
/* Minimal declarations for public XPLM entry points used by this plugin.
   X-Plane resolves these symbols when it loads the .xpl bundle. */
typedef void *XPLMDataRef;typedef int XPLMPluginID;typedef int XPLMHostApplicationID;
typedef float (*XPLMFlightLoop_f)(float,float,int,void *);
#if defined(__GNUC__)
#define VRMIN_EXPORT __attribute__((visibility("default")))
#else
#define VRMIN_EXPORT
#endif
void XPLMGetVersions(int *,int *,XPLMHostApplicationID *);
XPLMDataRef XPLMFindDataRef(const char *);
int XPLMCanWriteDataRef(XPLMDataRef);
float XPLMGetDataf(XPLMDataRef);
void XPLMSetDataf(XPLMDataRef,float);
void XPLMDebugString(const char *);
void XPLMRegisterFlightLoopCallback(XPLMFlightLoop_f,float,void *);
void XPLMUnregisterFlightLoopCallback(XPLMFlightLoop_f,void *);
#endif
