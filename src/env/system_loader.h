// system_loader.h
#ifndef SYSTEM_LOADER_H
#define SYSTEM_LOADER_H

#include <sstream>
#include <string>
#include <fstream>
#include <stdexcept>
#include "core/constants.h"
#include "env/solar_system.h"
#include "core/sim_time.h"

inline std::vector<std::string> splitLine(const std::string& s) {
	std::istringstream iss(s);
	std::vector<std::string> out;
	std::string tok;
	while(iss >> tok) out.push_back(tok);
	return out;
}

inline SolarSystem buildFromFile(const std::string& loadPath) {
	std::ifstream file(loadPath);
	if(!file.is_open()) {
		throw std::runtime_error("cannot open system file");
	}
	
	SolarSystem sys;
	std::string line;
	BodyInfo info;
	BodyState state;
	while(std::getline(file, line)) {		
		std::vector<std::string> tokens = splitLine(line);
		if(tokens.empty()) continue;
		
		const std::string& key = tokens[0];
		
		if(key.starts_with("//")) continue;
		
		if(key == "{") {
			info = {};
			state = {};
		} else if(key == "}") {
			if(info.name.empty() || info.naifId == -1 || std::isnan(info.mu)) {
				throw std::runtime_error("malformed fields in system file");
			}
			if(info.j2 != -1 && info.referenceRadius != -1) {
				info.j2Coefficient = (3.0/2.0)*info.j2*info.mu*info.referenceRadius*info.referenceRadius;
			}
			
			sys.addBody(info, state);
		} else if(key == "epoch0") {
			if(tokens.size() < 7) {
				throw std::runtime_error("epoch0 line does not contain enough tokens");
			}
			sys.epoch0 = TDBFromGregorian(std::stoi(tokens[1]), std::stoi(tokens[2]), std::stoi(tokens[3]), std::stoi(tokens[4]), std::stoi(tokens[5]), std::stod(tokens[6]));
		} else if(key == "name") {
			info.name = tokens[1];
		} else if(key == "naifId") {
			info.naifId = std::stoi(tokens[1]);
		} else if(key == "mu") {
			info.mu = std::stod(tokens[1]) * 1e9;
		} else if(key == "radius") {
			info.radius = std::stod(tokens[1]) * 1e3;
		} else if(key == "parent") {
			if(std::stoi(tokens[1]) == -1) {
				info.parentIndex = noParent;
			} else {
				info.parentIndex = sys.indexOf(std::stoi(tokens[1]));
			}
		} else if(key == "pole") {
			if(tokens.size() < 3) {
				throw std::runtime_error("pole line does not contain 2 entries");
			}
			double RA = std::stod(tokens[1]) * constants::deg_to_rad;
			double DEC = std::stod(tokens[2]) * constants::deg_to_rad;
			
			info.poleVec = Vec3(std::cos(DEC)*std::cos(RA), std::cos(DEC)*std::sin(RA), std::sin(DEC));
		} else if(key == "j2") {
			info.j2 = std::stod(tokens[1]);
		} else if(key == "refrad") {
			info.referenceRadius = std::stod(tokens[1]) * 1e3;
		} else if(key == "position") {
			if(tokens.size() < 4) {
				throw std::runtime_error("position line does not contain 3 entries");
			}
			state.position = Vec3(std::stod(tokens[1]), std::stod(tokens[2]), std::stod(tokens[3])) * 1e3;
		} else if(key == "velocity") {
			if(tokens.size() < 4) {
				throw std::runtime_error("velocity line does not contain 3 entries");
			}
			state.velocity = Vec3(std::stod(tokens[1]), std::stod(tokens[2]), std::stod(tokens[3])) * 1e3;
		} else {
			throw std::runtime_error("unknown token detected");
		}
	}
	
	return sys;
}

#endif