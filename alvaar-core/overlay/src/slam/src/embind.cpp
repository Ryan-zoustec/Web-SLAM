#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <emscripten/emscripten.h>

#include "./system.hpp"

using namespace emscripten;

EMSCRIPTEN_BINDINGS(Module)
{
    class_<System>("System")
        .constructor()
        .function("configure", &System::configure)
        .function("reset", &System::reset)
        .function("findCameraPoseWithIMU", &System::findCameraPoseWithIMU, allow_raw_pointers())
        .function("findCameraPose", &System::findCameraPose, allow_raw_pointers())
        .function("findCameraPoseWithSensors", &System::findCameraPoseWithSensors, allow_raw_pointers())
        .function("findPlane", &System::findPlane)
        .function("forceLost", &System::forceLost)
        .function("beginFrameExternal", &System::beginFrameExternal, allow_raw_pointers())
        .function("endFrameExternal", &System::endFrameExternal, allow_raw_pointers())
        .function("getFrameKeypoints", &System::getFrameKeypoints, allow_raw_pointers())
        .function("initFromDepth", &System::initFromDepth, allow_raw_pointers())
        .function("rescaleMap", &System::rescaleMap)
        .function("setFrameTime", &System::setFrameTime)
        .function("setDeterministic", &System::setDeterministic)
        .function("getFramePoints", &System::getFramePoints);
}