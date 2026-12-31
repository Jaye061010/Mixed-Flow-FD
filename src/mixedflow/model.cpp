// Run one demand schedule. Python prepares the routes and reads the CSV.
// Usage: model NET ROUTES CSV EDGE I|P|D SEED END_S [DIAGNOSTIC_PREFIX [PERIOD_S]]
#include <libsumo/libsumo.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

using libsumo::Edge;
using libsumo::Lane;
using libsumo::Simulation;
using libsumo::Vehicle;
using std::string;
using std::vector;

constexpr double dt = 0.1;              // seconds
constexpr double freeSpeed = 33.3;      // m/s
constexpr double minGap = 2.0;          // metres, also set on the SUMO vehicle type
constexpr double caccHeadway = 0.6;
constexpr double accHeadway = 1.1;
enum Mode { NoLeader = -1, HDV = 0, ACC = 1, CACC = 2 };

// Vehicle IDs in the route file are c0, h1, ... . The index is unique across both types.
int indexOf(const string& id) {
    return std::stoi(id.substr(1));
}

bool isCav(const string& id) {
    return id[0] == 'c';
}

// SplitMix64 gives the same draw for a given seed and ordered pair, even if
// those two cars meet again. The availability changes from step to step.
double pairThreshold(int seed, int follower, int leader) {
    uint64_t z = uint64_t(seed) * 0x9E3779B97F4A7C15ULL + (uint64_t(follower) << 32) + leader;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z ^= z >> 31;
    return double(z >> 11) / 9007199254740992.;
}

struct Road {
    double laneMetres = 0;
    double speedSum = 0;
    double availability = 1;
    int vehicles = 0;
};

using Roads = std::unordered_map<string, Road>;

Roads readRoads() {
    Roads roads;
    for (const auto& id : Edge::getIDList()) {
        if (id[0] == ':') continue;  // SUMO internal junction edges
        auto& road = roads[id];
        int lanes = Edge::getLaneNumber(id);
        for (int i = 0; i < lanes; ++i) {
            road.laneMetres += Lane::getLength(id + "_" + std::to_string(i));
        }
    }
    return roads;
}

struct Car {
    string edge;
    double speed = 0;
    double acceleration = 0;

    // Remember the last command so we can check what SUMO actually applied.
    double command = -1;
    bool issuedOnObservationEdge = false;
    int leader = -1;
    Mode mode = NoLeader;
};

struct FollowStats {
    int count = 0;
    double gapSum = 0;
    double speedSum = 0;
    int steadyCount = 0;
    double steadyError = 0;
};

// Counts cover one reporting window. Only the vehicle states carry over to the next one.
struct Window {
    int entered = 0, exited = 0, enteredCav = 0, exitedCav = 0;
    int collisions = 0, teleports = 0, stopped = 0, brakes = 0;
    double minAcceleration = 0;

    int steps = 0, cavSteps = 0, paired = 0, cc = 0, ch = 0, cooperative = 0;
    int switches = 0, samePairSwitches = 0;
    double speedSum = 0, availabilitySum = 0;
    FollowStats following[3];

    int checked = 0, overridden = 0, commands = 0, limited = 0;
    double speedError = 0;
};

// Read the whole step before computing commands. A follower can precede its
// leader in SUMO's ID list and must still see the current leader acceleration.
void observe(const vector<string>& ids, vector<Car>& cars, Roads& roads, Window& w, bool recordBrakes) {
    w.collisions += Simulation::getCollidingVehiclesNumber();
    w.teleports += Simulation::getStartingTeleportNumber();
    for (const auto& id : Simulation::getDepartedIDList()) {
        ++w.entered;
        w.enteredCav += isCav(id);
    }
    for (const auto& id : Simulation::getArrivedIDList()) {
        ++w.exited;
        w.exitedCav += isCav(id);
    }

    for (auto& [id, road] : roads) {
        road.vehicles = 0;
        road.speedSum = 0;
    }
    for (const auto& id : ids) {
        Car& car = cars.at(indexOf(id));
        car.speed = Vehicle::getSpeed(id);
        car.acceleration = Vehicle::getAcceleration(id);
        car.edge = Vehicle::getRoadID(id);

        if (recordBrakes) {
            w.brakes += car.acceleration < -4.500001;
            w.minAcceleration = std::min(w.minAcceleration, car.acceleration);
        }
        if (car.speed < 0.1) ++w.stopped;
        if (car.issuedOnObservationEdge && car.command >= 0) {
            double error = std::abs(car.command - car.speed);
            ++w.checked;
            w.speedError += error;
            if (error > 1e-4) ++w.overridden;
        }

        if (car.edge.empty() || car.edge[0] == ':') continue;
        Road& road = roads.at(car.edge);
        ++road.vehicles;
        road.speedSum += car.speed;
    }

    // Equation (1) uses vehicles/km/lane and m/s. Keep the same evaluation
    // order as the experiment for the threshold test at the next step.
    for (auto& [id, road] : roads) {
        double exponent = -3.0;
        if (road.vehicles) {
            exponent += 0.02 * 1000 * road.vehicles / road.laneMetres;
            exponent += 0.01 * road.speedSum / road.vehicles;
        }
        road.availability = 1.0 / (1.0 + std::exp(exponent));
    }
}

Mode followMode(const string& policy, bool cav, bool cc, int seed, int i, int j, double availability) {
    if (!cav) return HDV;
    if (policy == "I") return CACC;  // ideal case, even behind an HDV
    if (!cc) return ACC;
    if (policy == "P") return CACC;  // all adjacent CAVs can cooperate
    return pairThreshold(seed, i, j) < availability ? CACC : ACC;
}

void countPair(Window& w, const Car& car, const Car& leader, int j, Mode mode,
               bool cc, double gap, double dv, double availability) {
    ++w.paired;
    w.cc += cc;
    w.ch += mode != HDV && !cc;
    w.cooperative += mode == CACC;
    if (cc) w.availabilitySum += availability;
    if (mode != HDV && car.mode > HDV && car.mode != mode) {
        ++w.switches;
        if (car.leader == j) ++w.samePairSwitches;
    }

    auto& stats = w.following[mode];
    ++stats.count;
    stats.gapSum += gap;
    stats.speedSum += car.speed;

    // Compare net gaps with the equilibrium formulas only in near-steady traffic.
    double v = car.speed;
    if (v > 1 && v < freeSpeed && std::abs(dv) < 0.5 &&
        std::abs(car.acceleration) < 0.3 && std::abs(leader.acceleration) < 0.3) {
        double expected;
        if (mode == HDV) {
            expected = (minGap + 1.5 * v) / std::sqrt(1.0 - std::pow(v / freeSpeed, 4));
        } else {
            expected = minGap + (mode == CACC ? caccHeadway : accHeadway) * v;
        }
        ++stats.steadyCount;
        stats.steadyError += std::abs(gap - expected);
    }
}

void drive(const string& id, vector<Car>& cars, const Roads& roads, Window& w,
           const string& observationEdge, const string& policy, int seed) {
    int i = indexOf(id);
    Car& car = cars.at(i);
    double v = car.speed;
    bool cav = isCav(id);
    bool observed = car.edge == observationEdge;
    if (observed) {
        ++w.steps;
        w.cavSteps += cav;
        w.speedSum += v;
    }

    // Without a leader, the CAV asks for 2 m/s² and the HDV uses IDM's free term.
    double acceleration = cav ? 2.0 : 2.0 * (1.0 - std::pow(v / freeSpeed, 4));
    Mode mode = NoLeader;
    int j = -1;
    auto [leaderId, distance] = Vehicle::getLeader(id, 500.);
    if (!leaderId.empty()) {
        j = indexOf(leaderId);
        const Car& leader = cars.at(j);
        double gap = distance + minGap;  // getLeader subtracts the follower's minGap
        double dv = v - leader.speed;
        bool cc = cav && isCav(leaderId);
        const auto& edge = car.edge[0] == ':' ? observationEdge : car.edge;
        double availability = roads.at(edge).availability;
        mode = followMode(policy, cav, cc, seed, i, j, availability);

        if (mode == CACC) {
            acceleration = leader.acceleration + 0.2 * (gap - minGap - caccHeadway * v) - 3.0 * dv;
        } else if (mode == ACC) {
            acceleration = 0.23 * (gap - minGap - accHeadway * v) - 0.07 * dv;
        } else {
            double desiredGap = minGap + 1.5 * v + v * dv / 4.0;
            acceleration -= 2.0 * std::pow(desiredGap / std::max(0.01, gap), 2);
        }

        if (observed) countPair(w, car, leader, j, mode, cc, gap, dv, availability);
    }

    car.mode = mode;
    car.leader = j;
    double cap = std::min(freeSpeed, Vehicle::getAllowedSpeed(id));
    double bounded = std::clamp(acceleration, -4.5, 2.0);
    car.command = std::clamp(v + dt * bounded, 0.0, cap);
    car.issuedOnObservationEdge = observed;
    Vehicle::setSpeed(id, car.command);

    // Record our clipping here. SUMO's safety overrides are checked next step.
    if (observed) {
        ++w.commands;
        w.limited += std::abs(v + dt * acceleration - car.command) > 1e-4;
    }
}

void writeHeader(std::ostream& out, bool recordBrakes) {
    out << "end_s,entered,exited,entered_C,exited_C,waiting,active,collision_veh,teleport,"
           "stopped_s,lane_m,T_s,D_m,Tc_s,N,Npair,Ncc,Nch,Ncacc,sum_rcc,switches,"
           "same_pair_switches,checks,overrides,absolute_dv,commands,limited";
    if (recordBrakes) out << ",brake_steps,min_acc";
    for (const string& mode : {"HDV", "ACC", "CACC"}) {
        out << ",n_" << mode << ",sum_gap_" << mode << ",sum_v_" << mode
            << ",steady_n_" << mode << ",steady_abs_m_" << mode;
    }
    out << '\n';
}

void writeWindow(std::ostream& out, const Window& w, int end, double length,
                 size_t active, bool recordBrakes) {
    out << end << ',' << w.entered << ',' << w.exited << ',' << w.enteredCav << ',' << w.exitedCav
        << ',' << Simulation::getPendingVehicles().size() << ',' << active << ',' << w.collisions
        << ',' << w.teleports << ',' << w.stopped * dt << ',' << length << ',' << w.steps * dt
        << ',' << w.speedSum * dt << ',' << w.cavSteps * dt << ',' << w.steps << ',' << w.paired
        << ',' << w.cc << ',' << w.ch << ',' << w.cooperative << ',' << w.availabilitySum
        << ',' << w.switches << ',' << w.samePairSwitches << ',' << w.checked << ',' << w.overridden
        << ',' << w.speedError << ',' << w.commands << ',' << w.limited;
    if (recordBrakes) out << ',' << w.brakes << ',' << w.minAcceleration;
    for (const auto& stats : w.following) {
        out << ',' << stats.count << ',' << stats.gapSum << ',' << stats.speedSum
            << ',' << stats.steadyCount << ',' << stats.steadyError;
    }
    out << '\n';
}

int main(int argc, char** argv) {
    if (argc < 8 || argc > 10) return 2;
    try {
        const int period = argc == 10 ? std::stoi(argv[9]) : 30;
        if (period != 10 && period != 30) return 2;
        const bool recordBrakes = period == 10;
        const string observationEdge = argv[4];
        const string policy = argv[5];
        const int seed = std::stoi(argv[6]);
        const int end = std::stoi(argv[7]);
        vector<string> options = {
            "-n", argv[1], "-r", argv[2], "--seed", argv[6], "--step-length", "0.1",
            "--no-step-log", "true", "--duration-log.disable", "true", "--time-to-teleport", "-1",
            "--collision.action", "warn", "--collision.mingap-factor", "0",
            "--xml-validation", "never", "--xml-validation.net", "never"
        };
        if (argc >= 9) {
            string prefix = argv[8];
            options.insert(options.end(), {
                "--lanechange-output", prefix + ".lc.xml",
                "--tripinfo-output", prefix + ".trip.xml",
                "--additional-files", prefix + ".add.xml"
            });
        }

        Simulation::load(options);
        Roads roads = readRoads();
        double length = roads.at(observationEdge).laneMetres;
        std::ofstream out(argv[3]);
        if (!out) throw std::runtime_error("Cannot open the simulation CSV.");
        out << std::setprecision(12);
        writeHeader(out, recordBrakes);

        vector<Car> cars(50001);
        Window window;
        for (int step = 1; step <= end * 10; ++step) {
            Simulation::step();
            auto ids = Vehicle::getIDList();
            observe(ids, cars, roads, window, recordBrakes);
            for (const auto& id : ids) {
                drive(id, cars, roads, window, observationEdge, policy, seed);
            }
            if (step % (10 * period) == 0) {
                writeWindow(out, window, step / 10, length, ids.size(), recordBrakes);
                window = Window{};
            }
        }
        Simulation::close();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 3;
    }
    return 0;
}
