#include "main.h"
#include "lemlib/configs.h"
#include "lemlib/autos.h"
#include <cmath>
#include <cstring>
#include <random>
#include <vector>
#include <algorithm>

// ======================= SETTINGS (measure / tune these) =======================
constexpr int    NUM_PARTICLES = 500;
constexpr double WALL_DISTANCE_FROM_CENTER = 70.2;  // in, field center -> INSIDE face of wall. MEASURE YOUR FIELD.

// How unsure we are about the starting pose
constexpr double START_POSITION_NOISE_IN = 1.5;
constexpr double START_HEADING_NOISE_DEG = 3.0;

// How much odometry can be wrong as the robot moves (standard deviations)
constexpr double FORWARD_NOISE_PER_INCH          = 0.05;  // in of error per in driven
constexpr double SIDEWAYS_SLIP_PER_INCH          = 0.03;  // in of sideways slip per in driven
constexpr double HEADING_NOISE_PER_DEGREE_TURNED = 0.05;  // deg of error per deg turned
constexpr double HEADING_NOISE_PER_INCH_DRIVEN   = 0.10;  // deg of error per in driven
constexpr double MIN_POSITION_NOISE_IN           = 0.002; // never exactly zero
constexpr double MIN_HEADING_NOISE_DEG           = 0.01;

// How much we trust the distance sensors
constexpr double MIN_SENSOR_ERROR_IN     = 0.6;   // ~15 mm up close
constexpr double SENSOR_ERROR_PERCENT    = 0.05;  // 5% of the reading at long range
constexpr double MIN_SENSOR_RANGE_IN     = 1.0;
constexpr double MAX_SENSOR_RANGE_IN     = 78.0;  // ~2000 mm
constexpr double CHANCE_READING_IS_VALID = 0.85;  // the rest are treated as possible blocked/bad readings
constexpr double MAX_WALL_ANGLE_DEG      = 35.0;  // ignore a sensor hitting a wall more steeply than this

// Only use the sensors after the robot has moved this much (avoids reusing the same reading)
constexpr double MOVE_BEFORE_SENSOR_UPDATE_IN  = 0.5;
constexpr double TURN_BEFORE_SENSOR_UPDATE_DEG = 2.0;

// Small random jitter added after resampling so particles don't become identical copies
constexpr double RESAMPLE_JITTER_POSITION_IN = 0.1;
constexpr double RESAMPLE_JITTER_HEADING_DEG = 0.3;

// ======================= DISTANCE SENSOR MOUNTS =======================
// forward_offset: inches from robot center toward the FRONT (negative = behind center)
// right_offset:   inches from robot center toward the RIGHT (negative = left of center)
// facing_angle:   direction the sensor points relative to the robot's front
//                 (0 = front, 90 = right, 180 = back, 270 = left)
struct DistanceSensorMount {
    pros::Distance* sensor;
    double forward_offset;
    double right_offset;
    double facing_angle;
};
DistanceSensorMount distance_sensors[] = {   // PLACEHOLDERS: measure your robot
    {&front_dist,  1.0,  0.0,   0},
    {&right_dist,  0.0,  1.0,  90},
    {&back_dist,  -1.0,  0.0, 180},
    {&left_dist,   0.0, -1.0, 270},
};
constexpr int NUM_SENSORS = sizeof(distance_sensors) / sizeof(distance_sensors[0]);

// ======================= FIELD OBSTACLES =======================
// Rectangles (field coordinates, inches) that block the distance sensors:
// goals, barriers, etc. Fill in for the current season, e.g. {-24, -3, 24, 3}.
struct FieldObstacle { double min_x, min_y, max_x, max_y; };
std::vector<FieldObstacle> field_obstacles = {};

// ======================= FILTER STATE =======================
// Each particle is one guess of where the robot might be.
// weight = how likely that guess is (all weights add up to 1).
struct Particle { double x, y, heading, weight; };
static Particle particles[NUM_PARTICLES];

static std::random_device random_seed;
static std::mt19937 random_generator(random_seed());

static pros::Mutex particle_lock;                 // stops the task and your code using particles at once
static pros::Task* mcl_background_task = nullptr;
static lemlib::Pose previous_odom_pose(0, 0, 0);
static lemlib::Pose odom_pose_at_last_sensor_update(0, 0, 0);

// ======================= HELPERS =======================
static double sin_degrees(double degrees) { return std::sin(degrees * M_PI / 180.0); }
static double cos_degrees(double degrees) { return std::cos(degrees * M_PI / 180.0); }

// Keeps an angle in the range [-180, 180)
static double wrap_angle(double angle) {
    angle = std::fmod(angle + 180.0, 360.0);
    if (angle < 0) angle += 360.0;
    return angle - 180.0;
}

// Random number from a bell curve centered on 0 with the given standard deviation
static double random_noise(double std_dev) {
    static std::normal_distribution<double> standard_bell_curve(0.0, 1.0);
    return std_dev * standard_bell_curve(random_generator);
}

static void scatter_particles_around(const lemlib::Pose& center,
                                     double position_noise, double heading_noise) {
    for (auto& particle : particles) {
        particle.x       = center.x + random_noise(position_noise);
        particle.y       = center.y + random_noise(position_noise);
        particle.heading = wrap_angle(center.theta + random_noise(heading_noise));
        particle.weight  = 1.0 / NUM_PARTICLES;
    }
}

// Where a sensor sits on the field if the robot is at (robot_x, robot_y, robot_heading)
static void get_sensor_position(double robot_x, double robot_y, double robot_heading,
                                const DistanceSensorMount& mount,
                                double& sensor_x, double& sensor_y) {
    sensor_x = robot_x + mount.forward_offset * sin_degrees(robot_heading)
                       + mount.right_offset   * cos_degrees(robot_heading);
    sensor_y = robot_y + mount.forward_offset * cos_degrees(robot_heading)
                       - mount.right_offset   * sin_degrees(robot_heading);
}

// Distance from (start_x, start_y) pointing in 'direction' (0 = +Y, clockwise +)
// to the first wall or obstacle it would hit.
// hit_angle_cosine (optional): 1 = hit the surface head-on, near 0 = barely grazing it.
static double distance_to_nearest_surface(double start_x, double start_y, double direction,
                                          double* hit_angle_cosine = nullptr) {
    const double dir_x = sin_degrees(direction);
    const double dir_y = cos_degrees(direction);
    double closest_distance = 1e9;
    double closest_hit_cosine = 1.0;

    auto record_hit = [&](double distance, double cosine) {
        if (distance > 0 && distance < closest_distance) {
            closest_distance = distance;
            closest_hit_cosine = cosine;
        }
    };

    // Field walls
    const double wall = WALL_DISTANCE_FROM_CENTER;
    if (dir_x >  1e-6) record_hit(( wall - start_x) / dir_x, std::fabs(dir_x));
    if (dir_x < -1e-6) record_hit((-wall - start_x) / dir_x, std::fabs(dir_x));
    if (dir_y >  1e-6) record_hit(( wall - start_y) / dir_y, std::fabs(dir_y));
    if (dir_y < -1e-6) record_hit((-wall - start_y) / dir_y, std::fabs(dir_y));

    // Obstacles: find where the ray enters and exits each rectangle along x and along y
    for (const FieldObstacle& box : field_obstacles) {
        double x_entry, x_exit, y_entry, y_exit;

        if (std::fabs(dir_x) < 1e-9) {                 // ray is vertical
            if (start_x < box.min_x || start_x > box.max_x) continue;
            x_entry = -1e9; x_exit = 1e9;
        } else {
            double to_min = (box.min_x - start_x) / dir_x;
            double to_max = (box.max_x - start_x) / dir_x;
            x_entry = std::min(to_min, to_max);
            x_exit  = std::max(to_min, to_max);
        }

        if (std::fabs(dir_y) < 1e-9) {                 // ray is horizontal
            if (start_y < box.min_y || start_y > box.max_y) continue;
            y_entry = -1e9; y_exit = 1e9;
        } else {
            double to_min = (box.min_y - start_y) / dir_y;
            double to_max = (box.max_y - start_y) / dir_y;
            y_entry = std::min(to_min, to_max);
            y_exit  = std::max(to_min, to_max);
        }

        const double box_entry = std::max(x_entry, y_entry);
        const double box_exit  = std::min(x_exit, y_exit);
        if (box_entry > box_exit || box_entry <= 0) continue;  // missed it, or started inside it

        // Entered through a side facing x or a side facing y?
        const double cosine = (x_entry > y_entry) ? std::fabs(dir_x) : std::fabs(dir_y);
        record_hit(box_entry, cosine);
    }

    if (hit_angle_cosine) *hit_angle_cosine = closest_hit_cosine;
    return closest_distance;
}

// Weighted average of all particles = best guess of the robot's pose.
// cloud_size (optional): how spread out the particles are, in inches.
static lemlib::Pose average_particle_pose(double* cloud_size = nullptr) {
    double average_x = 0, average_y = 0, heading_sin_total = 0, heading_cos_total = 0;
    for (const auto& particle : particles) {
        average_x         += particle.weight * particle.x;
        average_y         += particle.weight * particle.y;
        heading_sin_total += particle.weight * sin_degrees(particle.heading);
        heading_cos_total += particle.weight * cos_degrees(particle.heading);
    }
    if (cloud_size) {
        double average_squared_distance = 0;
        for (const auto& particle : particles) {
            const double off_x = particle.x - average_x;
            const double off_y = particle.y - average_y;
            average_squared_distance += particle.weight * (off_x * off_x + off_y * off_y);
        }
        *cloud_size = std::sqrt(average_squared_distance);
    }
    const double average_heading = std::atan2(heading_sin_total, heading_cos_total) * 180.0 / M_PI;
    return lemlib::Pose(average_x, average_y, average_heading);
}

// ======================= FILTER STEPS =======================
// Step 1: move every particle by the same amount odometry moved, plus some random error.
static void move_particles_with_odometry(const lemlib::Pose& current_odom,
                                         const lemlib::Pose& previous_odom) {
    const double change_x       = current_odom.x - previous_odom.x;
    const double change_y       = current_odom.y - previous_odom.y;
    const double change_heading = wrap_angle(current_odom.theta - previous_odom.theta);
    const double mid_heading    = previous_odom.theta + change_heading / 2.0;

    // Convert the field movement into "how far forward" and "how far sideways" the robot went
    const double forward_move  = change_x * sin_degrees(mid_heading) + change_y * cos_degrees(mid_heading);
    const double sideways_move = change_x * cos_degrees(mid_heading) - change_y * sin_degrees(mid_heading);
    const double distance_moved = std::hypot(forward_move, sideways_move);

    if (distance_moved < 1e-4 && std::fabs(change_heading) < 1e-3) return;  // robot is still

    const double forward_noise  = FORWARD_NOISE_PER_INCH * distance_moved + MIN_POSITION_NOISE_IN;
    const double sideways_noise = SIDEWAYS_SLIP_PER_INCH * distance_moved + MIN_POSITION_NOISE_IN;
    const double heading_noise  = HEADING_NOISE_PER_DEGREE_TURNED * std::fabs(change_heading)
                                + HEADING_NOISE_PER_INCH_DRIVEN * distance_moved
                                + MIN_HEADING_NOISE_DEG;

    for (auto& particle : particles) {
        const double noisy_forward  = forward_move   + random_noise(forward_noise);
        const double noisy_sideways = sideways_move  + random_noise(sideways_noise);
        const double noisy_turn     = change_heading + random_noise(heading_noise);
        const double particle_mid_heading = particle.heading + noisy_turn / 2.0;

        particle.x += noisy_forward  * sin_degrees(particle_mid_heading)
                    + noisy_sideways * cos_degrees(particle_mid_heading);
        particle.y += noisy_forward  * cos_degrees(particle_mid_heading)
                    - noisy_sideways * sin_degrees(particle_mid_heading);
        particle.heading = wrap_angle(particle.heading + noisy_turn);
    }
}

// Step 2: give each particle a score based on how well its predicted sensor
// readings match the real ones. Returns true if at least one sensor was used.
static bool weigh_particles_with_sensors() {
    const lemlib::Pose best_guess = average_particle_pose();
    const double min_hit_cosine = std::cos(MAX_WALL_ANGLE_DEG * M_PI / 180.0);

    double sensor_readings[NUM_SENSORS];
    bool   sensor_usable[NUM_SENSORS];
    int    usable_sensor_count = 0;

    for (int s = 0; s < NUM_SENSORS; s++) {
        sensor_readings[s] = distance_sensors[s].sensor->get() / 25.4;  // mm -> in (9999 = nothing seen)
        sensor_usable[s] = sensor_readings[s] > MIN_SENSOR_RANGE_IN
                        && sensor_readings[s] < MAX_SENSOR_RANGE_IN;

        if (sensor_usable[s]) {
            // Decided once from the best guess, so every particle is judged on the same sensors
            double sensor_x, sensor_y, hit_cosine;
            get_sensor_position(best_guess.x, best_guess.y, best_guess.theta,
                                distance_sensors[s], sensor_x, sensor_y);
            distance_to_nearest_surface(sensor_x, sensor_y,
                                        best_guess.theta + distance_sensors[s].facing_angle,
                                        &hit_cosine);
            if (hit_cosine < min_hit_cosine) sensor_usable[s] = false;
        }
        if (sensor_usable[s]) usable_sensor_count++;
    }
    if (usable_sensor_count == 0) return false;

    // Baseline score so one blocked sensor can't completely wipe out a good particle
    const double bad_reading_score = (1.0 - CHANCE_READING_IS_VALID) / MAX_SENSOR_RANGE_IN;
    double total_weight = 0;

    for (auto& particle : particles) {
        const bool outside_field = std::fabs(particle.x) > WALL_DISTANCE_FROM_CENTER
                                || std::fabs(particle.y) > WALL_DISTANCE_FROM_CENTER;
        if (outside_field) { particle.weight = 0; continue; }

        double new_weight = particle.weight;
        for (int s = 0; s < NUM_SENSORS; s++) {
            if (!sensor_usable[s]) continue;

            double sensor_x, sensor_y;
            get_sensor_position(particle.x, particle.y, particle.heading,
                                distance_sensors[s], sensor_x, sensor_y);
            const double predicted_distance = distance_to_nearest_surface(
                sensor_x, sensor_y, particle.heading + distance_sensors[s].facing_angle);

            const double allowed_error = std::max(MIN_SENSOR_ERROR_IN,
                                                  SENSOR_ERROR_PERCENT * sensor_readings[s]);
            const double reading_error = predicted_distance - sensor_readings[s];
            const double match_score =
                std::exp(-reading_error * reading_error / (2 * allowed_error * allowed_error))
                / (allowed_error * std::sqrt(2 * M_PI));

            new_weight *= CHANCE_READING_IS_VALID * match_score + bad_reading_score;
        }
        particle.weight = new_weight;
        total_weight += new_weight;
    }

    // Every particle scored ~0: the filter is lost, so start over around odometry
    if (!(total_weight > 1e-300) || !std::isfinite(total_weight)) {
        scatter_particles_around(chassis.getPose(),
                                 START_POSITION_NOISE_IN * 3, START_HEADING_NOISE_DEG * 3);
        return true;
    }

    for (auto& particle : particles) particle.weight /= total_weight;  // make weights add to 1
    return true;
}

// Step 3: replace low-weight particles with copies of high-weight ones.
// Uses evenly spaced picks along the running total of weights (systematic resampling).
static void resample_particles() {
    static Particle new_particles[NUM_PARTICLES];
    const double pick_spacing = 1.0 / NUM_PARTICLES;
    std::uniform_real_distribution<double> random_start(0.0, pick_spacing);
    const double first_pick = random_start(random_generator);

    double running_weight_total = particles[0].weight;
    int source_index = 0;

    for (int new_index = 0; new_index < NUM_PARTICLES; new_index++) {
        const double pick_point = first_pick + new_index * pick_spacing;
        while (pick_point > running_weight_total && source_index < NUM_PARTICLES - 1) {
            source_index++;
            running_weight_total += particles[source_index].weight;
        }

        Particle copy = particles[source_index];
        copy.x       += random_noise(RESAMPLE_JITTER_POSITION_IN);
        copy.y       += random_noise(RESAMPLE_JITTER_POSITION_IN);
        copy.heading  = wrap_angle(copy.heading + random_noise(RESAMPLE_JITTER_HEADING_DEG));
        copy.weight   = pick_spacing;
        new_particles[new_index] = copy;
    }
    std::memcpy(particles, new_particles, sizeof(particles));
}

// ======================= BACKGROUND TASK =======================
static void mcl_task_loop() {
    while (true) {
        particle_lock.take(TIMEOUT_MAX);

        const lemlib::Pose current_odom = chassis.getPose();
        move_particles_with_odometry(current_odom, previous_odom_pose);
        previous_odom_pose = current_odom;

        const double distance_since_update = std::hypot(
            current_odom.x - odom_pose_at_last_sensor_update.x,
            current_odom.y - odom_pose_at_last_sensor_update.y);
        const double turn_since_update = std::fabs(
            wrap_angle(current_odom.theta - odom_pose_at_last_sensor_update.theta));

        if (distance_since_update > MOVE_BEFORE_SENSOR_UPDATE_IN ||
            turn_since_update > TURN_BEFORE_SENSOR_UPDATE_DEG) {

            if (weigh_particles_with_sensors()) {
                // "Effective particle count": how many particles really matter.
                // When too few carry the weight, resample.
                double sum_of_squared_weights = 0;
                for (const auto& particle : particles)
                    sum_of_squared_weights += particle.weight * particle.weight;
                const double effective_particle_count = 1.0 / sum_of_squared_weights;
                if (effective_particle_count < NUM_PARTICLES / 2.0) resample_particles();
            }
            odom_pose_at_last_sensor_update = current_odom;
        }

        particle_lock.give();
        pros::delay(20);
    }
}

// ======================= PUBLIC API =======================
// x, y in FIELD coordinates (origin at field center, walls at about ±70 in).
void MCLinitialize(float x, float y, float theta) {
    particle_lock.take(TIMEOUT_MAX);
    chassis.setPose(x, y, theta);
    const lemlib::Pose start_pose = chassis.getPose();
    scatter_particles_around(start_pose, START_POSITION_NOISE_IN, START_HEADING_NOISE_DEG);
    previous_odom_pose = odom_pose_at_last_sensor_update = start_pose;
    particle_lock.give();

    if (!mcl_background_task) mcl_background_task = new pros::Task([] { mcl_task_loop(); }, "MCL");
}

// Push the MCL best guess into LemLib odometry. Call only while the robot is NOT moving.
// Skips the correction if the particles are too spread out or the jump is suspiciously big.
// By default keeps the IMU heading, since it's usually better than the filter's.
bool MCLapply(double max_correction_in = 6.0,
              double max_cloud_size_in = 1.5,
              bool also_correct_heading = false) {
    particle_lock.take(TIMEOUT_MAX);

    double cloud_size;
    const lemlib::Pose best_guess = average_particle_pose(&cloud_size);
    const lemlib::Pose odom_pose  = chassis.getPose();
    const double correction_size  = std::hypot(best_guess.x - odom_pose.x, best_guess.y - odom_pose.y);

    const bool confident = cloud_size < max_cloud_size_in && correction_size < max_correction_in;
    if (confident) {
        const double new_heading = also_correct_heading ? best_guess.theta : odom_pose.theta;
        chassis.setPose(best_guess.x, best_guess.y, new_heading);
        // Reset the baseline so this pose jump isn't mistaken for the robot moving
        previous_odom_pose = odom_pose_at_last_sensor_update = chassis.getPose();
    }

    particle_lock.give();
    return confident;
}

void MCLMoveToPose(double x, double y, double theta, int timeout,
                   lemlib::MoveToPoseParams params = {}) {
    chassis.moveToPose(x, y, theta, timeout, params, false);  // waits until the move finishes
    MCLapply();
}

// Print MCL guess vs odometry; useful while pushing the robot around by hand.
void MCLdebug() {
    particle_lock.take(TIMEOUT_MAX);
    double cloud_size;
    const lemlib::Pose best_guess = average_particle_pose(&cloud_size);
    const lemlib::Pose odom_pose  = chassis.getPose();
    particle_lock.give();

    printf("MCL %.2f %.2f %.1f | odom %.2f %.2f %.1f | cloud size %.2f in\n",
           best_guess.x, best_guess.y, best_guess.theta,
           odom_pose.x, odom_pose.y, odom_pose.theta, cloud_size);
}