/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the smoke and the sparks of the viewer and the cameras (add_smoke(), emit_sparks(), ...).

#pragma once
#include "mujoco_stage/Simulator.h"
#include "mujoco/mujoco.h"
#include "Ink.h"
#include "Layers.h"
#include "PointData.h"
#include "ScreenCaptions.h"
#include "ScreenFont.h"
#include <array>
#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief ParticleSnapshot is what is seen of the smoke, of the sparks, of the lasers of the arrows, of the texts, of the zones, of the ghosts and of the
 *        point clouds at an
 *        instant.
 */
struct ParticleSnapshot
{
    using Vector = std::array<float, 3>;
    struct Puff
    {
        Vector position;
        float size, angle;
        std::array<float, 4> rgba;
    };
    struct Spark
    {
        Vector position, velocity;
        float age, width;  // the age goes from 0 to 1
    };
    struct Flash
    {
        Vector position;
        float size, age;
    };
    struct Beam
    {
        Vector start, end;
        bool hits;  // something, at its end
        float width, intensity;
        std::array<float, 3> rgb;
    };
    std::vector<Puff> puffs;
    std::vector<Spark> sparks;
    std::vector<Flash> flashes;
    std::vector<Beam> beams;
    struct Arrow
    {
        Vector start, end;
        float width;
        std::array<float, 4> rgba;
    };
    std::vector<Arrow> arrows;
    struct Text
    {
        Vector position;  // below the text, in the middle
        std::string text;
        float size;  // of the capital letters
        std::array<float, 4> rgba;
    };
    std::vector<Text> texts;
    struct Zone
    {
        Simulator::ZONE shape;
        Vector position;
        std::array<Vector, 3> axes;
        Vector size;
        std::array<float, 4> rgba;
    };
    std::vector<Zone> zones;
    struct Ghost
    {
        struct Part  // a geometry of the model
        {
            int type, mesh;
            std::array<float, 16> pose;  // as OpenGL reads it
            Vector size;
        };
        std::vector<Part> parts;
        std::array<float, 4> rgba;
    };
    std::vector<Ghost> ghosts;
    struct Cloud
    {
        PointDataPtr points;
        Vector position;
        std::array<Vector, 3> axes;  // of the frame of the points
        float size;                  // the side of each point
        std::array<float, 4> rgba;   // the color is that of the points that do not have their own one
    };
    std::vector<Cloud> clouds;
    struct Tongue  // a piece of a flame
    {
        Vector position;
        float size, angle;  // half of its width
        std::array<float, 4> rgba, glow;
    };
    std::vector<Tongue> tongues;
    struct Paper  // a piece of confetti
    {
        Vector position;
        Vector x, y;  // from its center to its sides
        std::array<float, 3> rgb;
    };
    std::vector<Paper> papers;
    struct Measurement  // a distance
    {
        std::string name;
        std::array<Vector, 2> points;
        double distance;
        std::array<float, 4> rgba;
    };
    std::vector<Measurement> measurements;
    struct Ink  // a stroke of a pen
    {
        InkTriangles triangles;
        int body;
        std::array<float, 16> pose;  // of the body, as OpenGL reads it
    };
    std::vector<Ink> inks;
    struct Wake  // the air behind something that moves, which bends the light: a trail with the style AIR
    {
        std::vector<Vector> points;  // the last one is where it is now
        std::vector<float> ages;     // of the points, from 0 to 1: it vanishes
        double travelled;            // up to the first point: its rings stay where they are when it loses points
        float radius;
        std::array<float, 4> rgba;   // the opacity is how much it is seen
    };
    std::vector<Wake> wakes;
    std::vector<ScreenCaption> captions;  // which CaptionPainter draws
};

/**
 * @brief ParticlePainter draws a snapshot on the scene that mjr_render() just drew, with OpenGL. The objects in front hide it.
 *        Only the arrows, the clouds and the ghosts change the depth of the image. Each OpenGL context needs its own painter.
 */
class ParticlePainter
{
public:
    void draw(const mjvScene& scn, const mjrContext& con, ParticleSnapshot& snapshot);  // it sorts the puffs
    void free_textures();                                    // the context must be current
    void forget_textures() { texture_ = text_texture_ = air_texture_ = 0; }  // the context was lost, with its textures

private:
    unsigned int texture_ = 0, text_texture_ = 0, air_texture_ = 0;
    int air_width_ = 0, air_height_ = 0;  // of its texture, which is a copy of the image
};

/**
 * @brief Particles has the smoke, the sparks, the lasers, the arrows, the texts, the zones, the ghosts and the point clouds. They are only drawn: they push nothing, and no sensor detects them.
 *
 * They advance with each step of the simulation, and what is seen only depends on the time that is asked, not on when it is
 * drawn. So the window, the cameras and a replay that goes backwards show the same.
 */
class Particles
{
public:
    using Vector = ParticleSnapshot::Vector;
    static constexpr double SPARKS_LAST = 0.9;    // seconds, at most
    static constexpr double CONFETTI_LASTS = 8;

    // What the smoke, the lasers, the arrows, the texts, the zones, the ghosts and the point clouds come out of
    struct Source
    {
        std::string source_name;
        Simulator::TRAIL_SOURCE source = Simulator::TRAIL_SOURCE::BODY;
        std::string layer = Layers::DEFAULT;  // the smoke, the flames and the lasers do not use it
    };
    // Where it is: its position, its rotation matrix (by rows), its z axis and its body (-1: none). False if it does not exist
    struct Place
    {
        std::array<mjtNum, 3> position, z;
        std::array<mjtNum, 9> rotation;
        int body;
    };
    using PlaceOf = std::function<bool(const Source&, const mjData*, Place&)>;
    // The distance between two bodies, now: its points and its value. False if it cannot be computed
    struct Measurement;
    using Measure = std::function<bool(const Measurement&, const mjData*, ParticleSnapshot::Measurement&)>;
    Particles(PlaceOf place_of, Measure measure, const Layers& layers)
        : place_of_(std::move(place_of)), measure_(std::move(measure)), layers_(layers) {}

    struct Smoke : Source
    {
        float size = 0.04f;  // of the puffs when they come out: they grow
        float duration = 2.5f;
        float intensity = 0.4f;  // from 0 to 1
        std::array<float, 3> rgb{};
        bool enabled = true;
        // Where it was in the last step
        bool placed = false;
        Vector position{};
        double pending = 0;  // fraction of the next puff
    };

    // A ray along the z axis of its source, up to the first thing that it finds. It has no state: it is where its source is
    struct Laser : Source
    {
        float intensity = 0.5f;  // from 0 to 1
        std::array<float, 3> rgb{};
        float width = 0.004f;
        float range = 100;
        bool enabled = true;
    };

    // The same ray, which leaves ink where it hits. What it drew is in its InkDrawing
    struct Pen : Source
    {
        std::array<float, 4> rgba{};
        float width = 0.004f;
        float range = 0.01f;
        bool enabled = true;
        bool replayed = false;  // what it draws is that of a recording
    };

    // A vector that starts at its source. It has no state either
    struct Arrow : Source
    {
        std::array<double, 3> vector{};  // in the world
        float scale = 1;                 // meters per unit of the vector
        std::array<float, 4> rgba{};
        float width = 0.01f;
        bool enabled = true;  // it is seen
    };

    // A text near its source, that faces the camera. It has no state either
    struct Text : Source
    {
        std::string text;                // UTF-8
        std::array<double, 3> offset{};  // from the source, in the world
        float size = 0.04f;              // height of the capital letters, in meters
        std::array<float, 4> rgba{};
        bool enabled = true;  // it is seen
    };

    // A transparent shape that moves and turns with its source. It has no state either
    struct Zone : Source
    {
        Simulator::ZONE shape = Simulator::ZONE::SPHERE;
        std::array<double, 3> position{};            // its pose, in the frame of its source
        std::array<double, 4> rotation{1, 0, 0, 0};  // a unit quaternion
        std::array<double, 3> size{};                // see Simulator::ZONE
        std::array<float, 4> rgba{};
        bool enabled = true;  // it is seen
        bool listed = true;   // in the panels
    };

    // A transparent copy of its source, which is a body, and of everything attached below it, with other joint positions. What was
    // not set is that of the source
    struct Ghost : Source
    {
        std::array<float, 4> rgba{};
        bool has_base = false;
        std::array<double, 7> base{0, 0, 0, 1, 0, 0, 0};  // the pose of the body in the world: position and quaternion
        std::map<std::string, double> joints;             // only of one degree of freedom
        bool enabled = true;                              // it is seen
    };

    struct Cloud : Source
    {
        PointDataPtr points;  // never null
        std::array<double, 3> position{};            // the pose of the frame of the points, in the frame of its source
        std::array<double, 4> rotation{1, 0, 0, 0};  // a unit quaternion
        float size = 0.01f;
        std::array<float, 4> rgba{};
        bool enabled = true;  // it is seen
    };

    // It only depends on the time and on its source, so a recording does not need anything else
    struct Flame : Source
    {
        float size = 0.1f;       // its width
        float intensity = 0.6f;  // from 0 to 1
        std::array<float, 3> rgb{};
        bool enabled = true;
    };

    // The distance between its source, which is a body, and another body. It has no state either
    struct Measurement : Source
    {
        std::string other_name;  // of the other body
        Simulator::MEASUREMENT type = Simulator::MEASUREMENT::SURFACES;
        Simulator::MeasurementScopes scopes;
        std::array<float, 4> rgba{};
        bool enabled = true;  // it is seen
        bool from_file = false;  // of the scene: the one that the program adds with the same name replaces it
    };

    // A text on the screen, or a callout: the text, a frame around its source and a line between them. It has no state either. The source of a text
    // on the screen is the world
    struct Caption : Source
    {
        std::string text;                     // UTF-8
        std::array<float, 2> position{};      // see ScreenCaption
        float size = 32;                      // the same
        std::array<float, 4> rgba{};
        std::shared_ptr<const ScreenFont> font = ScreenFont::get(Simulator::FONT::SANS);
        bool with_children = false;  // the frame of a callout: with what hangs from its body
        Simulator::CALLOUT_STYLE style = Simulator::CALLOUT_STYLE::FRAME;  // of a callout
        std::optional<std::array<float, 4>> line_rgba = {}, text_rgba = {};  // of a callout. None: those of its style
        std::array<float, 4> line_color() const;
        std::array<float, 4> text_color() const;
        bool enabled = true;         // it is seen
        bool from_file = false;      // as in Measurement
    };
    enum class CAPTION
    {
        SCREEN_TEXT,
        CALLOUT
    };

    // The smokes: from any thread
    bool add_smoke(const std::string& name, const Smoke& smoke);  // false if the name is used
    bool set_smoke_intensity(const std::string& name, const float& intensity);  // false if it does not exist
    bool set_smoke_enabled(const std::string& name, const bool& flag);
    bool remove_smoke(const std::string& name);
    std::map<std::string, Smoke> smokes();
    /// Removes the smokes, the lasers, the arrows, the texts, the zones and the ghosts for which it returns false
    void update_sources(const std::function<bool(Source&)>& update);
    /// Removes some smokes and puts others, which go on if they were there
    void replace_smokes(const std::set<std::string>& removed, const std::map<std::string, Smoke>& smokes);
    long version() const { return version_; }  // it changes with all of them, but not with what has its own version

    // The lasers: from any thread
    bool add_laser(const std::string& name, const Laser& laser);            // false if the name is used
    bool change_laser(const std::string& name, const std::function<void(Laser&)>& change);  // false if it does not exist
    bool remove_laser(const std::string& name);
    std::map<std::string, Laser> lasers();
    void replace_lasers(const std::set<std::string>& removed, const std::map<std::string, Laser>& lasers);
    // The pens: from any thread
    bool add_pen(const std::string& name, const Pen& pen);            // false if the name is used
    bool change_pen(const std::string& name, const std::function<void(Pen&)>& change);  // false if it does not exist
    bool remove_pen(const std::string& name);
    std::map<std::string, Pen> pens();
    void replace_pens(const std::set<std::string>& removed, const std::map<std::string, Pen>& pens);
    void end_replay_of_pens();  // they draw again
    /// Calls a function with what a pen drew. False if the pen does not exist
    bool use_drawing(const std::string& name, const std::function<void(InkDrawing&)>& use);
    void follow_drawings(const bool& flag);  // for take_news() of all of them, also those that are added later
    std::map<std::string, InkDrawing::News> take_drawing_news();  // of those that have some
    /// The bodies have other ids, or were removed: see InkDrawing::update_bodies()
    void cut_drawn_body(const std::string& name, const std::string& piece, const std::array<double, 3>& normal, const double& distance,
                        const std::array<double, 3>& position);  // see InkDrawing::cut_body()
    void update_drawn_bodies(const std::function<int(const std::string&)>& id_of);
    // The arrows: from any thread
    bool add_arrow(const std::string& name, const Arrow& arrow);           // false if the name is used
    bool set_arrow(const std::string& name, const std::array<double, 3>& vector);  // false if it does not exist
    bool set_arrow_visible(const std::string& name, const bool& flag);
    bool remove_arrow(const std::string& name);
    std::map<std::string, Arrow> arrows();
    void replace_arrows(const std::set<std::string>& removed, const std::map<std::string, Arrow>& arrows);
    long vectors_version() const { return vectors_version_; }  // it changes with the vectors of the arrows

    // The texts: from any thread
    bool add_text(const std::string& name, const Text& text);              // false if the name is used
    bool set_text(const std::string& name, const std::string& text);       // false if it does not exist
    bool set_text_visible(const std::string& name, const bool& flag);
    bool remove_text(const std::string& name);
    std::map<std::string, Text> texts();
    void replace_texts(const std::set<std::string>& removed, const std::map<std::string, Text>& texts);
    long words_version() const { return words_version_; }  // it changes with what the texts say

    // The zones: from any thread
    bool add_zone(const std::string& name, const Zone& zone);                      // false if the name is used
    bool set_zone_size(const std::string& name, const std::array<double, 3>& size);  // false if it does not exist
    bool set_zone_color(const std::string& name, const std::array<float, 4>& rgba);
    bool set_zone_visible(const std::string& name, const bool& flag);
    bool set_zone_listed(const std::string& name, const bool& flag);
    bool remove_zone(const std::string& name);
    std::map<std::string, Zone> zones();
    void replace_zones(const std::set<std::string>& removed, const std::map<std::string, Zone>& zones);
    long looks_version() const { return looks_version_; }  // it changes with the sizes and the colors of the zones

    // The ghosts: from any thread
    bool add_ghost(const std::string& name, const Ghost& ghost);  // false if the name is used
    /// change returns whether it changed something. False if it does not exist
    bool change_ghost(const std::string& name, const std::function<bool(Ghost&)>& change);
    bool remove_ghost(const std::string& name);
    std::map<std::string, Ghost> ghosts();
    void replace_ghosts(const std::set<std::string>& removed, const std::map<std::string, Ghost>& ghosts);
    long postures_version() const { return postures_version_; }  // it changes with their joints, their poses and their colors

    // The point clouds: from any thread
    bool add_cloud(const std::string& name, const Cloud& cloud);                // false if the name is used
    bool set_cloud_points(const std::string& name, const PointDataPtr& points);  // false if it does not exist
    bool set_cloud_visible(const std::string& name, const bool& flag);
    bool remove_cloud(const std::string& name);
    std::map<std::string, Cloud> clouds();
    void replace_clouds(const std::set<std::string>& removed, const std::map<std::string, Cloud>& clouds);
    long points_version() const { return points_version_; }  // it changes with the points

    // The flames: from any thread
    bool add_flame(const std::string& name, const Flame& flame);                              // false if the name is used
    bool change_flame(const std::string& name, const std::function<void(Flame&)>& change);  // false if it does not exist
    bool remove_flame(const std::string& name);
    std::map<std::string, Flame> flames();
    void replace_flames(const std::set<std::string>& removed, const std::map<std::string, Flame>& flames);

    // The measurements: from any thread
    bool add_measurement(const std::string& name, const Measurement& measurement);                      // false if the name is used, see from_file
    bool change_measurement(const std::string& name, const std::function<void(Measurement&)>& change);  // false if it does not exist
    bool remove_measurement(const std::string& name);
    std::map<std::string, Measurement> measurements();
    void replace_measurements(const std::set<std::string>& removed, const std::map<std::string, Measurement>& measurements);

    // The texts on the screen and the callouts: from any thread
    bool add_caption(const CAPTION& type, const std::string& name, const Caption& caption);  // false if the name is used, see from_file
    bool change_caption(const CAPTION& type, const std::string& name, const std::function<void(Caption&)>& change);  // false if it does not exist
    bool set_caption_text(const CAPTION& type, const std::string& name, const std::string& text);
    bool remove_caption(const CAPTION& type, const std::string& name);
    std::map<std::string, Caption> captions(const CAPTION& type);
    void replace_captions(const CAPTION& type, const std::set<std::string>& removed, const std::map<std::string, Caption>& captions);

    // The layers of the arrows, the texts, the zones, the ghosts and the point clouds: from any thread
    bool set_layer(const Simulator::LAYER_ELEMENT& type, const std::string& name, const std::string& layer);  // false if it does not exist
    bool get_layer(const Simulator::LAYER_ELEMENT& type, const std::string& name, std::string& layer);
    void empty_layer(const std::string& layer);  // what it has goes to the default one
    // Calls a function with the type, the name, the layer, enabled, and whether the panels list it, of each one
    void for_each_in_layers(const std::function<void(const Simulator::LAYER_ELEMENT&, const std::string&, const std::string&, bool, bool)>& function);

    struct BodyPose
    {
        std::array<mjtNum, 3> position;
        std::array<mjtNum, 4> rotation;
    };
    /// The poses of the bodies of a ghost, which are consecutive in the model: the first one is root, its source. The caller must
    /// hold the lock of the data
    static std::vector<BodyPose> ghost_poses(const Ghost& ghost, const mjModel* m, const mjData* d, const int& root);

    /// Where a laser goes, although it is disabled. False if its source does not exist. The caller must hold the physics lock
    bool beam(const Laser& laser, const mjModel* m, const mjData* d, ParticleSnapshot::Beam& beam) const;
    /// Where a pen touches a body, in the frame of the body, although it is disabled. The caller must hold the physics lock
    InkTouch touch(const Pen& pen, const mjModel* m, const mjData* d) const;

    /**
     * @brief emit_sparks makes sparks jump now, or at a given time. From any thread.
     */
    void emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed);
    void emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                     const double& time);
    /// The same, with pieces of paper
    void emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed, const float& size);
    void emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                       const float& size, const double& time);
    /// The bodies changed: the pieces of paper that were on them fall again
    void release_confetti();

    /**
     * @brief step advances to the time of the data. The caller must hold the physics lock: the sparks bounce on the geometries of
     *        the model.
     * @param max_elapsed If the time advanced more than this, it is a jump, and everything starts again.
     */
    void step(const mjModel* m, const mjData* d, const double& max_elapsed = 0.5);
    /// Removes the smoke, the sparks and the confetti: the time jumped
    void clear(const double& time);  // and what the pens drew

    /**
     * @brief snapshot gives what is seen with that data. The caller must hold the physics lock.
     * @param with_particles The smoke, the flames, the sparks, the confetti, the lasers and what the pens drew.
     * @param with_annotations The arrows, the texts, the zones and the ghosts.
     * @param with_captions The texts on the screen and the callouts: only for the window.
     */
    ParticleSnapshot snapshot(const mjModel* m, const mjData* d, const bool& with_particles = true,
                              const bool& with_annotations = true, const bool& with_captions = false);

    std::atomic<bool> in_cameras{true};              // the images of the cameras have the smoke, the flames, the sparks, the lasers and the ink
    std::atomic<bool> annotations_in_cameras{true};  // and the arrows, the texts, the zones and the ghosts

private:
    struct Puff
    {
        double birth;
        Vector position, velocity;  // at its birth
        std::array<float, 4> rgba;
        float size, duration, angle, spin, phase;
    };
    struct Spark
    {
        double birth;
        float duration, end;  // it can end before its duration, when it does not bounce any more
        float width;
        int bounces;
        Vector velocity;           // at the end of its path
        std::vector<Vector> path;  // its position every SPARK_STEP seconds since its birth
    };
    struct Flash
    {
        double birth;
        Vector position;
        float size;
    };
    struct Paper
    {
        double birth, start;  // it can fall again after its birth
        float duration;
        Vector velocity;           // at the end of its path
        std::vector<Vector> path;  // its position every PAPER_STEP seconds since its start
        std::array<float, 3> rgb;
        Vector axis;               // it tumbles about it
        float phase, spin, turn;   // of the tumbling, and how fast its axis turns about the vertical
        float size;                // its length
        float drag, ahead;         // ahead: seconds of its path that are known before, so that they are not all advanced at once
        int body = -1;             // on which it lies since the end of its path, with its place there
        Vector place{}, normal{};
        Vector position{};  // in the world, when it lies on a body
    };

    float _random(const float& from, const float& to)
    {
        return std::uniform_real_distribution<float>(from, to)(generator_);
    }
    void _clear(const double& time);
    void _emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                      const double& time);
    void _emit_smoke(Smoke& smoke, const bool& exists, const Vector& position, const double& time);
    void _advance(Spark& spark, const mjModel* m, const mjData* d, const Vector& gravity);
    void _emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                        const float& size, const double& time);
    void _advance(Paper& paper, const mjModel* m, const mjData* d, const Vector& gravity);
    Source* _find(const Simulator::LAYER_ELEMENT& type, const std::string& name);  // null if it does not exist
    static void _fall_again(Paper& paper, const Vector& position, const double& time);

    const PlaceOf place_of_;
    const Measure measure_;
    const Layers& layers_;
    std::mutex mutex_;  // of everything
    std::map<std::string, Smoke> smokes_;
    std::map<std::string, Laser> lasers_;
    std::map<std::string, Pen> pens_;
    std::map<std::string, InkDrawing> drawings_;  // of all the pens
    bool drawings_followed_ = false;
    std::map<std::string, Arrow> arrows_;
    std::map<std::string, Text> texts_;
    std::map<std::string, Zone> zones_;
    std::map<std::string, Ghost> ghosts_;
    std::map<std::string, Cloud> clouds_;
    std::map<std::string, Flame> flames_;
    std::map<std::string, Measurement> measurements_;
    std::map<std::string, Caption> screen_texts_, callouts_;
    TargetPoints target_points_;  // of the callouts
    std::map<std::string, Caption>& _captions(const CAPTION& type) { return type == CAPTION::CALLOUT ? callouts_ : screen_texts_; }
    std::atomic<long> version_{0}, vectors_version_{0}, words_version_{0}, looks_version_{0}, postures_version_{0}, points_version_{0};
    std::vector<Puff> puffs_;
    std::vector<Spark> sparks_;
    std::vector<Flash> flashes_;
    std::vector<Paper> papers_;
    std::mt19937 generator_{1};
    double time_ = 0;
};

}  // namespace mujoco_stage
