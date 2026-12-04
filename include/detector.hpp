#ifndef DETECTOR_HPP
#define DETECTOR_HPP

#include <vector>
#include <onnxruntime_cxx_api.h> // Not sure if we are using this yet
#include "Target.hpp"


class Detector {
    public:
        Detector(char * model_path);
        virtual std::vector<Target> processInput() = 0;
        virtual void configureProviders();
};

#endif