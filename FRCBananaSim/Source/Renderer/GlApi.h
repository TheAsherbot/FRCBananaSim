/**
 * @file GlApi.h
 * @brief Platform-neutral OpenGL / OpenGL ES 3.2 header include for Desktop PCVR and Standalone Quest builds.
 */

#pragma once

#if defined(__ANDROID__) || defined(FRCBANANASIM_GLES)
    #include <GLES3/gl32.h>
    #ifndef FRCBANANASIM_USE_GLES
        #define FRCBANANASIM_USE_GLES 1
    #endif
#else
    #include <glad/glad.h>
    #ifndef FRCBANANASIM_USE_GLES
        #define FRCBANANASIM_USE_GLES 0
    #endif
#endif
