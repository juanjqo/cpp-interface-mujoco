/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the recordings of the simulation (Simulator::start_state_recording()).

#pragma once
#include <mujoco_stage/Simulator.h>
#include "BodyLayers.h"
#include "mujoco/mujoco.h"
#include "PointData.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// A model held in memory, and compiled
//--------------------------------------------------------------------------------------------------

struct VFSDeleter
{
    void operator()(mjVFS* vfs) const { mj_deleteVFS(vfs); delete vfs; }
};
using VFSPtr = std::unique_ptr<mjVFS, VFSDeleter>;

/**
 * @brief The specification of a model, its files, and the model compiled from them. The caller takes what it keeps.
 */
struct CompiledModel
{
    VFSPtr vfs;
    mjSpec* spec = nullptr;
    mjModel* model = nullptr;
    SceneTexts texts;  // that its file had: they are not in the model

    CompiledModel() = default;
    CompiledModel(const CompiledModel&) = delete;
    CompiledModel& operator=(const CompiledModel&) = delete;
    ~CompiledModel()
    {
        if (model) mj_deleteModel(model);
        if (spec) mj_deleteSpec(spec);
    }
};

/// Throws if the model is not valid
void compile_model(const Model& source, CompiledModel& compiled);

//--------------------------------------------------------------------------------------------------
// Bytes
//--------------------------------------------------------------------------------------------------

class ByteWriter
{
public:
    std::vector<char> bytes;

    void raw(const void* data, const std::size_t& size)
    {
        const char* p = static_cast<const char*>(data);
        bytes.insert(bytes.end(), p, p + size);
    }
    template <typename T>
    void value(const T& v)
    {
        static_assert(std::is_trivially_copyable_v<T>);
        raw(&v, sizeof(T));
    }
    void text(const std::string& s)
    {
        value(static_cast<std::uint64_t>(s.size()));
        raw(s.data(), s.size());
    }
};

/**
 * @brief ByteReader reads what a ByteWriter wrote. It throws if there are no more bytes: the file is damaged.
 */
class ByteReader
{
public:
    ByteReader(const char* data, const std::size_t& size) : data_(data), size_(size) {}
    explicit ByteReader(const std::vector<char>& bytes) : ByteReader(bytes.data(), bytes.size()) {}

    const char* raw(const std::uint64_t& size)
    {
        if (size > size_ - position_)
            throw std::runtime_error("The recording is damaged.");
        const char* p = data_ + position_;
        position_ += size;
        return p;
    }
    template <typename T>
    T value()
    {
        static_assert(std::is_trivially_copyable_v<T>);
        T v;
        std::memcpy(&v, raw(sizeof(T)), sizeof(T));
        return v;
    }
    std::string text()
    {
        const std::uint64_t size = value<std::uint64_t>();
        const char* p = raw(size);
        return std::string(p, size);
    }
    bool at_end() const { return position_ == size_; }
    std::size_t left() const { return size_ - position_; }

private:
    const char* data_;
    std::size_t size_;
    std::size_t position_ = 0;
};

//--------------------------------------------------------------------------------------------------
// What is recorded
//--------------------------------------------------------------------------------------------------

/**
 * @brief The values of a step: everything that mj_step() needs to compute it again. The state (mjSTATE_INTEGRATION, with
 *        the controls and the external forces), the motor commands, and the poses of the sites, the welds and the fixed
 *        bodies, which can change in the model during the simulation.
 *
 * To replay a step, its values are set and MuJoCo computes it: the positions, contacts, forces and sensors are then
 * those of the simulation. The next step starts from its own values, so no error accumulates, even in another computer.
 */
struct RowLayout
{
    static constexpr int MOTOR_SIZE = 6;  // active, position, velocity, force, kp, kd

    int state = 0;
    int motors = 0;        // where they start
    int sites = 0;         // the positions, and then the quaternions
    int welds = 0;         // the eq_data of each one
    int bodies = 0;        // the position and the quaternion of the fixed ones
    int size = 0;
    std::vector<int> weld_ids;  // those between bodies
    std::vector<int> body_ids;  // attached to the world without joints: set_initial_pose() and the GUI move them

    explicit RowLayout(const mjModel* m);
};

/// Writes the state and the poses of the model. The motor commands are left to the caller.
void write_row(const mjModel* m, const mjData* d, const RowLayout& layout, double* row);
/// Sets the state and the poses of the model
void apply_row(mjModel* m, mjData* d, const RowLayout& layout, const double* row);

/**
 * @brief What happens between two steps, given by the program.
 */
struct RecordedEvent
{
    enum class Type : std::uint8_t
    {
        CLEAR,    // the state jumped (e.g., a reset): the plots and trails start again
        FRAMES,   // the poses of all the reference frames
        PLOT,     // a value of plot(): the id of its name, the time and the values
        MESSAGE,  // of log_message()
        SPARKS,   // of emit_sparks(): the position, the direction, the intensity and the speed
        CONFETTI,  // the same, of emit_confetti(), and the size
    };
    Type type = Type::CLEAR;
    long step = 0;  // the steps recorded before it
    std::vector<char> bytes;
};

/**
 * @brief StateRecorder writes a recording in a file, in its own thread.
 *
 * The thread that steps the simulation only copies the values of the step in a queue whose memory is reserved from the
 * beginning. The rest, also writing the model, is done in the thread of the recorder.
 *
 * The file has blocks, each one with its type and its size. A program that crashes leaves a file that can be replayed until
 * its last complete block (about a second before).
 *
 * If an object is cut, the file goes on with the new model: a block NEXT, and those of the model again. The format is then the version 2,
 * which the versions before 2.34.0 do not read.
 *
 * The first block, HEAD, says which version of the library wrote it. It must stay like this in any other format (add what is
 * new at its end), so that all the versions can say which one to use. tests/recordings has files of other versions.
 */
class StateRecorder
{
public:
    /**
     * @param model Gives the model to write in the file. It is called in the thread of the recorder.
     * @param reference The model that is simulated. It is only read now.
     */
    StateRecorder(const std::string& file, const mjModel* reference, std::function<Model()> model);
    ~StateRecorder();
    StateRecorder(const StateRecorder&) = delete;
    StateRecorder& operator=(const StateRecorder&) = delete;

    /// The simulation goes on with another model, with the same timestep. No step can be added meanwhile. It waits until what was
    /// recorded is written. The arguments are those of the constructor.
    void change_model(const mjModel* reference, std::function<Model()> model);

    const RowLayout& layout() const { return layout_; }
    const std::string& file() const { return file_; }

    // One step: write its values in begin_row() and then call end_row(). These two, only from one thread at a time.
    // If the queue is full, it waits for the disk, or it returns nullptr, and the step is lost.
    double* begin_row(const bool& wait);
    void end_row();

    // From any thread
    void add_event(const RecordedEvent::Type& type, const void* data = nullptr, const std::size_t& size = 0);
    void add_plot(const std::string& name, const double& time, const double* values, const std::size_t& n);
    /// What the program draws, all together: it is given again when something changes, except the poses of the frames
    void add_drawings(std::vector<char> bytes);
    /// The smokes of the program, all together, when something of them changes
    void add_smokes(std::vector<char> bytes);
    /// The vectors of the arrows, when only they change, which can be at every step
    void add_vectors(std::vector<char> bytes);
    /// The same with what the texts say
    void add_texts(std::vector<char> bytes);
    /// And with the sizes and the colors of the zones
    void add_zones(std::vector<char> bytes);
    /// And with the joints, the poses and the colors of the ghosts
    void add_ghosts(std::vector<char> bytes);
    /// And what the pens drew since the last call
    void add_inks(std::vector<char> bytes);
    /// And with all the layers, and what each one has, when something of them changes
    void add_layers(std::vector<char> bytes);
    /// And with the points of a cloud, which are written in the thread of the file
    void add_points(const std::string& name, const PointDataPtr& points);

    long steps() const { return head_; }
    long lost_steps() const { return lost_; }
    double timestep() const { return timestep_; }
    bool failed() const { return failed_; }  // the thread ended with an error, which finish() throws

    /// Waits until the thread does not use the model given in the constructor any more
    void wait_for_model() const { model_written_.wait(false); }
    /// Writes what is left and closes the file. Throws if the file could not be written.
    void finish();

private:
    std::string file_;
    std::ofstream out_;
    RowLayout layout_;
    double timestep_;
    std::function<Model()> model_;
    std::vector<char> header_, arrays_;
    std::string names_;

    std::size_t capacity_;  // rows of the queue
    std::unique_ptr<double[]> rows_;
    std::atomic<long> head_{0}, tail_{0};  // steps added, and written
    std::atomic<long> lost_{0};
    std::atomic<bool> finishing_{false}, failed_{false}, model_written_{false};
    bool finished_ = false;
    bool changing_model_ = false;  // the thread ends, but not the recording
    bool is_first_model_ = true;
    std::string error_;

    struct Drawings { long step; std::vector<char> bytes; };
    std::mutex events_mutex_;
    std::condition_variable wake_up_;
    std::vector<RecordedEvent> events_;
    std::size_t events_size_ = 0;
    std::vector<Drawings> drawings_, smokes_, vectors_, texts_, zones_, ghosts_, layers_, inks_;
    struct Points { long step; std::string name; PointDataPtr points; };
    std::vector<Points> points_;
    bool has_smokes_ = false;  // something was added to smokes_
    std::map<std::string, int> plot_ids_;
    std::vector<std::string> new_plots_;

    std::thread thread_;

    void _set_model(const mjModel* reference, std::function<Model()> model);
    void _run();
    void _write_model();
    void _write_steps(const bool& all, const bool& is_end = false);
    void _write_block(const char* type, const std::vector<char>& bytes);
    std::vector<char> last_frames_;     // of the blocks before
    std::vector<RecordedEvent> waiting_;  // events of the steps that are not written yet
};

/**
 * @brief StateRecording reads a recording. Not from several threads at once.
 */
class StateRecording
{
public:
    explicit StateRecording(const std::string& file);

    const std::string& file() const { return file_; }
    long steps() const { return steps_; }
    double timestep() const { return timestep_; }
    const std::vector<std::string>& plots() const { return plots_; }

    /// The model of the state after `step` steps: it has several ones if objects were cut
    int model_index(const long& step) const;
    int models() const { return static_cast<int>(models_.size()); }
    long first_step(const int& model) const { return models_[model].first; }
    /// Compiles a recorded model, with the exact values that it had
    void compile(CompiledModel& compiled, const int& index) const;
    /// A recorded model: its text and its files
    Model model(const int& index) const;

    /// The values of a step, until the next call
    const double* row(const long& step);
    /// The events before a step, i.e., after `step` steps, until the next call of row() or events()
    std::vector<const RecordedEvent*> events(const long& step);
    /// The poses of the reference frames after `step` steps (nullptr: there are none)
    const std::vector<char>* frames(const long& step);
    /// Which drawings there are after `step` steps (-1: none), and their bytes
    int drawings_index(const long& step) const;
    std::vector<char> drawings(const int& index) const;
    /// The same with the smokes
    int smokes_index(const long& step) const;
    std::vector<char> smokes(const int& index) const;
    /// The same with the vectors of the arrows
    int vectors_index(const long& step) const;
    std::vector<char> vectors(const int& index) const;
    /// And with what the texts say
    int texts_index(const long& step) const;
    std::vector<char> texts(const int& index) const;
    /// And with the sizes and the colors of the zones
    int zones_index(const long& step) const;
    std::vector<char> zones(const int& index) const;
    /// And with the joints, the poses and the colors of the ghosts
    int ghosts_index(const long& step) const;
    /// And with the layers (-1 in the files of the versions that did not record them)
    int layers_index(const long& step) const;
    std::vector<char> layers(const int& index) const;
    /// What the pens drew, in memory: a replay that goes backwards needs all of it again
    int inks_index(const long& step) const;
    const std::vector<char>& inks(const int& index) const { return inks_[index].bytes; }
    /// The points of a cloud at a step: the index, or -1, and the points
    int points_index(const std::string& name, const long& step) const;
    PointDataPtr points(const std::string& name, const int& index) const;
    std::vector<char> ghosts(const int& index) const;
    /// After how many steps they were recorded
    long smokes_step(const int& index) const { return smokes_[index].step; }
    long vectors_step(const int& index) const { return vectors_[index].step; }
    long texts_step(const int& index) const { return texts_[index].step; }
    long zones_step(const int& index) const { return zones_[index].step; }
    long ghosts_step(const int& index) const { return ghosts_[index].step; }
    bool has_particles() const { return !smokes_.empty(); }  // smoke, sparks or confetti

private:
    struct Block
    {
        std::uint64_t offset, size;
        long first, count;  // of steps
        int row_size;
    };
    struct RecordedModel
    {
        long first;  // step
        int row_size;
        std::uint64_t offset = 0, size = 0, arrays_offset = 0, arrays_size = 0;
    };
    std::vector<RecordedModel> models_;
    struct DrawingsBlock { std::uint64_t offset, size; long step; };

    std::string file_;
    mutable std::ifstream in_;
    int mujoco_version_ = 0;
    std::string library_version_, library_commit_;  // empty in the files of 1.10.4 and before
    [[noreturn]] void _throw_other_version(const std::string& reason) const;
    double timestep_ = 0;
    long steps_ = 0;
    std::vector<Block> blocks_;
    std::vector<DrawingsBlock> drawings_, smokes_, vectors_, texts_, zones_, ghosts_, layers_;
    struct InkBlock { long step; std::vector<char> bytes; };
    std::vector<InkBlock> inks_;
    std::map<std::string, std::vector<DrawingsBlock>> points_;
    static int _index_of(const std::vector<DrawingsBlock>& blocks, const long& step);
    std::vector<std::string> plots_;

    // The last blocks used
    struct Decoded
    {
        int block = -1;
        std::vector<double> rows;
        std::vector<char> frames;
        bool has_frames = false;
        std::vector<RecordedEvent> events;
    };
    Decoded cache_[2];
    int last_used_ = 0;

    std::vector<char> _read(const std::uint64_t& offset, const std::uint64_t& size) const;
    const Decoded& _block_of(const long& step);
};

/**
 * @brief export_recording writes signals of a recording in a .csv file, a row per step. It opens the recording and compiles
 *        its model by itself, so it can run in any thread.
 */
void export_recording(const std::string& recording, const std::string& file,
                      const Simulator::RecordedSignals& signals);

}  // namespace mujoco_stage
