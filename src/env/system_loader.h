// system_loader.h
#ifndef SYSTEM_LOADER_H
#define SYSTEM_LOADER_H

#include <string>
#include "env/solar_system.h"

SolarSystem buildFromFile(const std::string& loadPath);

#endif