// system_loader.cpp
#include <stdexcept>
#include <cmath>
#include <optional>
#include <fstream>
#include <sstream>
#include "env/system_loader.h"
#include "env/solar_system.h"
#include "env/body_info.h"
#include "core/sim_time.h"
#include "core/constants.h"

namespace {
	std::vector<std::string> splitLine(const std::string& s) {
		std::istringstream iss(s);
		std::vector<std::string> out;
		std::string tok;
		while(iss >> tok) out.push_back(tok);
		return out;
	}
}

SolarSystem buildFromFile(const std::string& loadPath) {
	std::ifstream file(loadPath);
	if(!file.is_open()) {
		throw std::runtime_error("cannot open system file");
	}
	
	SolarSystem sys;
	std::string line;
	BodyInfo info;
	StateVector state;
	// J2 inputs are collected per block and assembled at "}"
	std::optional<double> j2, refrad;
	std::optional<Vec3> pole;
	while(std::getline(file, line)) {		
		std::vector<std::string> tokens = splitLine(line);
		if(tokens.empty()) continue;
		
		const std::string& key = tokens[0];
		
		if(key.starts_with("//")) continue;
		
		if(key == "{") {
			info = {};
			state = {};
			j2.reset();
			refrad.reset();
			pole.reset();
		} else if(key == "}") {
			if(info.name.empty() || info.naifId == -1 || std::isnan(info.mu)) {
				throw std::runtime_error("malformed fields in system file");
			}
			if(j2.has_value() != refrad.has_value()) {
				throw std::runtime_error("j2 and refrad must be given together (" + info.name + ")");
			}
			if(j2) {
				if(!pole) {
					throw std::runtime_error("j2 requires a pole line (" + info.name + ")");
				}
				Oblateness ob;
				ob.poleVec = *pole;
				ob.j2 = *j2;
				ob.referenceRadius = *refrad;
				ob.j2Coefficient = (3.0/2.0)*ob.j2*info.mu*ob.referenceRadius*ob.referenceRadius;
				info.oblateness = ob;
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
			
			pole = Vec3(std::cos(DEC)*std::cos(RA), std::cos(DEC)*std::sin(RA), std::sin(DEC));
		} else if(key == "j2") {
			j2 = std::stod(tokens[1]);
		} else if(key == "refrad") {
			refrad = std::stod(tokens[1]) * 1e3;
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