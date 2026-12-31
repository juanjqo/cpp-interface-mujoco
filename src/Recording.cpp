/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Recording.h"
#include "MujocoPlugins.h"
#include "mujoco_stage_commit.h"
#include "mujoco/mjxmacro.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <set>

namespace mujoco_stage
{

namespace
{
constexpr char MAGIC[8] = {'D', 'Q', 'M', 'J', 'R', 'E', 'C', '1'};
constexpr std::size_t MAGIC_NAME = sizeof(MAGIC) - 1;  // the last character is the version of the format
constexpr char MAGIC_SEVERAL_MODELS = '2';
constexpr std::size_t BLOCK_HEADER = 4 + sizeof(std::uint64_t);  // the type and the size

// The positions of the points take 16 bits per axis, of the box that has them, if the error is less than half a millimeter
constexpr float MAX_POINT_STEP = 0.001f;

static void write_points(ByteWriter& bytes, const PointData& points)
{
    std::array<float, 3> low{}, high{}, step{};
    for (std::size_t i = 0; i < points.positions.size(); i++)
    {
        const float v = points.positions[i];
        low[i % 3] = i < 3 ? v : std::min(low[i % 3], v);
        high[i % 3] = i < 3 ? v : std::max(high[i % 3], v);
    }
    bool is_small = true;
    for (int k = 0; k < 3; k++)
    {
        step[k] = (high[k] - low[k])/65535;
        is_small = is_small && step[k] <= MAX_POINT_STEP;
    }
    bytes.value(static_cast<std::uint64_t>(points.size()));
    bytes.value(static_cast<std::uint8_t>(is_small));
    bytes.value(static_cast<std::uint8_t>(!points.colors.empty()));
    if (is_small)
    {
        bytes.value(low);
        bytes.value(step);
        std::vector<std::uint16_t> values(points.positions.size());
        for (std::size_t i = 0; i < values.size(); i++)
            if (step[i % 3] > 0)
                values[i] = static_cast<std::uint16_t>(std::clamp((points.positions[i] - low[i % 3])/step[i % 3] + 0.5f, 0.0f, 65535.0f));
        bytes.raw(values.data(), sizeof(std::uint16_t)*values.size());
    }
    else
        bytes.raw(points.positions.data(), sizeof(float)*points.positions.size());
    bytes.raw(points.colors.data(), points.colors.size());
}

static PointDataPtr read_points(ByteReader& reader)
{
    auto points = std::make_shared<PointData>();
    const std::uint64_t n = reader.value<std::uint64_t>();
    const bool is_small = reader.value<std::uint8_t>() != 0, has_colors = reader.value<std::uint8_t>() != 0;
    if (n > reader.left())  // before the multiplications
        throw std::runtime_error("The recording is damaged.");
    if (is_small)
    {
        const auto low = reader.value<std::array<float, 3>>(), step = reader.value<std::array<float, 3>>();
        const char* bytes = reader.raw(3*n*sizeof(std::uint16_t));
        points->positions.resize(3*n);
        for (std::size_t i = 0; i < points->positions.size(); i++)
        {
            std::uint16_t value;
            std::memcpy(&value, bytes + i*sizeof(value), sizeof(value));
            points->positions[i] = low[i % 3] + value*step[i % 3];
        }
    }
    else
    {
        const char* bytes = reader.raw(3*n*sizeof(float));
        points->positions.resize(3*n);
        if (n > 0)
            std::memcpy(points->positions.data(), bytes, 3*n*sizeof(float));
    }
    if (has_colors)
    {
        const char* bytes = reader.raw(3*n);
        points->colors.assign(bytes, bytes + 3*n);
    }
    return points;
}

/**
 * @brief for_each_array calls f(name, data, bytes) with the arrays of a model, except the large ones (the vertices of the
 *        meshes, the textures, ...), which come from its files.
 */
template <typename F>
void for_each_array(const mjModel* m, F&& f)
{
    constexpr std::size_t MAX_BYTES = 1 << 20;
    MJMODEL_POINTERS_PREAMBLE(m)
#define X(type, name, rows, columns)                                                                   \
    if (const std::size_t bytes = sizeof(type) * static_cast<std::size_t>(m->rows) * (columns);        \
        bytes > 0 && bytes <= MAX_BYTES)                                                               \
        f(#name, m->name, bytes);
    MJMODEL_POINTERS
#undef X
    f("opt", &m->opt, sizeof(m->opt));
    f("vis", &m->vis, sizeof(m->vis));
    f("stat", &m->stat, sizeof(m->stat));
}

std::string mujoco_name(const int& version)  // e.g., 4002000: MuJoCo 4.2.0
{
    return "MuJoCo " + std::to_string(version / 1000000) + "." + std::to_string(version / 1000 % 1000) + "."
           + std::to_string(version % 1000);
}

std::string names_of(const mjModel* m)
{
    return std::string(m->names, m->nnames);
}

bool same_elements(const mjModel* m, const std::string& names, const std::array<long, 7>& sizes)
{
    return names_of(m) == names
           && sizes == std::array<long, 7>{static_cast<long>(m->nq), static_cast<long>(m->nv), static_cast<long>(m->nu),
                                           static_cast<long>(m->nbody), static_cast<long>(m->ngeom),
                                           static_cast<long>(m->nsite),
                                           static_cast<long>(mj_stateSize(m, mjSTATE_INTEGRATION))};
}

std::array<long, 7> sizes_of(const mjModel* m)
{
    return {static_cast<long>(m->nq), static_cast<long>(m->nv), static_cast<long>(m->nu), static_cast<long>(m->nbody),
            static_cast<long>(m->ngeom), static_cast<long>(m->nsite),
            static_cast<long>(mj_stateSize(m, mjSTATE_INTEGRATION))};
}
}

//--------------------------------------------------------------------------------------------------
// Models
//--------------------------------------------------------------------------------------------------

void compile_model(const Model& source, CompiledModel& compiled)
{
    compiled.vfs.reset(new mjVFS);
    mjVFS* vfs = compiled.vfs.get();
    mj_defaultVFS(vfs);

    auto add_buffer = [&](const std::string& name, const void* buffer, const std::size_t& size)
    {
        if (size > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::invalid_argument("The file \"" + name + "\" of the model \"" + source.name
                                        + "\" is too large");
        const int result = mj_addBufferVFS(vfs, name.c_str(), buffer, static_cast<int>(size));
        if (result == 2)
            throw std::invalid_argument("The file \"" + name + "\" of the model \"" + source.name
                                        + "\" is repeated (an asset has the name of the model?)");
        if (result != 0)
            throw std::runtime_error("Failed to add the file \"" + name + "\" of the model \""
                                     + source.name + "\" to the virtual file system");
    };
    add_buffer(source.name, source.xml.data(), source.xml.size());
    for (const auto& [name, content] : source.assets)
        add_buffer(name, content.data(), content.size());

    char error[1000] = "";
    compiled.spec = parse_xml(source.name.c_str(), vfs, error, sizeof(error));
    if (!compiled.spec)
        throw std::runtime_error("Failed to load the model \"" + source.name + "\": " + error);
    compiled.texts = take_scene_texts(compiled.spec);
    compiled.model = mj_compile(compiled.spec, vfs);
    if (!compiled.model)
        throw std::runtime_error("Failed to load the model \"" + source.name + "\": " + mjs_getError(compiled.spec));
}

//--------------------------------------------------------------------------------------------------
// The values of a step
//--------------------------------------------------------------------------------------------------

RowLayout::RowLayout(const mjModel* m)
{
    state = static_cast<int>(mj_stateSize(m, mjSTATE_INTEGRATION));
    for (int i = 0; i < m->neq; i++)
        if (m->eq_type[i] == mjEQ_WELD && m->eq_objtype[i] == mjOBJ_BODY)
            weld_ids.push_back(i);
    motors = state;
    sites = motors + MOTOR_SIZE * static_cast<int>(m->nu);
    welds = sites + 7 * static_cast<int>(m->nsite);
    for (int i = 1; i < m->nbody; i++)
        if (m->body_parentid[i] == 0 && m->body_jntnum[i] == 0 && m->body_mocapid[i] < 0)
            body_ids.push_back(i);
    bodies = welds + mjNEQDATA * static_cast<int>(weld_ids.size());
    size = bodies + 7 * static_cast<int>(body_ids.size());
}

void write_row(const mjModel* m, const mjData* d, const RowLayout& layout, double* row)
{
    mj_getState(m, d, row, mjSTATE_INTEGRATION);
    mju_copy(row + layout.sites, m->site_pos, 3 * m->nsite);
    mju_copy(row + layout.sites + 3 * m->nsite, m->site_quat, 4 * m->nsite);
    double* weld = row + layout.welds;
    for (const int id : layout.weld_ids)
    {
        mju_copy(weld, m->eq_data + mjNEQDATA * id, mjNEQDATA);
        weld += mjNEQDATA;
    }
    double* body = row + layout.bodies;
    for (const int id : layout.body_ids)
    {
        mju_copy3(body, m->body_pos + 3 * id);
        mju_copy4(body + 3, m->body_quat + 4 * id);
        body += 7;
    }
}

void apply_row(mjModel* m, mjData* d, const RowLayout& layout, const double* row)
{
    mj_setState(m, d, row, mjSTATE_INTEGRATION);
    const double* pos = row + layout.sites;
    const double* quat = pos + 3 * m->nsite;
    for (int i = 0; i < m->nsite; i++)
        if (std::memcmp(m->site_pos + 3 * i, pos + 3 * i, 3 * sizeof(double)) != 0
            || std::memcmp(m->site_quat + 4 * i, quat + 4 * i, 4 * sizeof(double)) != 0)
        {
            mju_copy3(m->site_pos + 3 * i, pos + 3 * i);
            mju_copy4(m->site_quat + 4 * i, quat + 4 * i);
            m->site_sameframe[i] = mjSAMEFRAME_NONE;
        }
    const double* weld = row + layout.welds;
    for (const int id : layout.weld_ids)
    {
        mju_copy(m->eq_data + mjNEQDATA * id, weld, mjNEQDATA);
        weld += mjNEQDATA;
    }
    const double* body = row + layout.bodies;
    for (const int id : layout.body_ids)
    {
        mju_copy3(m->body_pos + 3 * id, body);
        mju_copy4(m->body_quat + 4 * id, body + 3);
        body += 7;
    }
}

//--------------------------------------------------------------------------------------------------
// StateRecorder
//--------------------------------------------------------------------------------------------------

StateRecorder::StateRecorder(const std::string& file, const mjModel* reference, std::function<Model()> model)
    : file_(file), layout_(reference), timestep_(reference->opt.timestep)
{
    out_.open(file, std::ios::binary);
    if (!out_)
        throw std::runtime_error("Failed to create the file \"" + file + "\".");

    ByteWriter header;
    header.value(static_cast<std::int32_t>(mj_version()));
    header.value(timestep_);
    header.value(static_cast<std::int32_t>(layout_.size));
    header.text(MUJOCO_STAGE_VERSION);
    header.text(MUJOCO_STAGE_COMMIT);
    header_ = std::move(header.bytes);
    _set_model(reference, std::move(model));
    thread_ = std::thread([this]() { _run(); });
}

void StateRecorder::_set_model(const mjModel* reference, std::function<Model()> model)
{
    layout_ = RowLayout(reference);
    names_ = names_of(reference);
    model_ = std::move(model);
    model_written_ = false;
    ByteWriter arrays;
    arrays.value(static_cast<std::int32_t>(mj_version()));
    arrays.text(names_);
    for (const long size : sizes_of(reference))
        arrays.value(static_cast<std::int64_t>(size));
    for_each_array(reference, [&](const char* name, const void* data, const std::size_t& size) {
        arrays.text(name);
        arrays.value(static_cast<std::uint64_t>(size));
        arrays.raw(data, size);
    });
    arrays_ = std::move(arrays.bytes);

    // The steps of 10 s, in at most 256 MB. The memory is written now, so that the simulation does not wait for it.
    const double rows = std::min(10 / timestep_, 256E6 / (sizeof(double) * layout_.size));
    capacity_ = static_cast<std::size_t>(std::max(16.0, rows));
    rows_ = std::make_unique<double[]>(capacity_ * layout_.size);
}

void StateRecorder::change_model(const mjModel* reference, std::function<Model()> model)
{
    if (finished_)
        return;
    changing_model_ = finishing_ = true;
    wake_up_.notify_one();
    thread_.join();
    if (failed_)
    {
        finished_ = true;
        return;
    }
    changing_model_ = finishing_ = is_first_model_ = false;
    _set_model(reference, std::move(model));
    thread_ = std::thread([this]() { _run(); });
}

StateRecorder::~StateRecorder()
{
    try
    {
        finish();
    }
    catch (const std::exception&) {}  // whoever needs to know calls finish()
}

double* StateRecorder::begin_row(const bool& wait)
{
    while (head_ - tail_.load(std::memory_order_acquire) >= static_cast<long>(capacity_))
    {
        if (!wait || failed_)
        {
            lost_++;
            return nullptr;
        }
        wake_up_.notify_one();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    return rows_.get() + (static_cast<std::size_t>(head_) % capacity_) * layout_.size;
}

void StateRecorder::end_row()
{
    head_.fetch_add(1);
}

void StateRecorder::add_event(const RecordedEvent::Type& type, const void* data, const std::size_t& size)
{
    static constexpr std::size_t MAX_SIZE = 256000000;  // if the disk does not keep up
    const char* bytes = static_cast<const char*>(data);
    std::lock_guard<std::mutex> lock(events_mutex_);
    if (events_size_ + size > MAX_SIZE || failed_)
        return;
    if ((type == RecordedEvent::Type::SPARKS || type == RecordedEvent::Type::CONFETTI) && !has_smokes_)
    {
        // No smokes: it says that the recording has sparks or confetti (see StateRecording::has_particles())
        ByteWriter none;
        none.value(std::uint64_t{0});
        smokes_.push_back({head_, std::move(none.bytes)});
        has_smokes_ = true;
    }
    events_size_ += size;
    events_.push_back({type, head_, std::vector<char>(bytes, bytes + size)});
}

void StateRecorder::add_plot(const std::string& name, const double& time, const double* values, const std::size_t& n)
{
    int id;
    {
        std::lock_guard<std::mutex> lock(events_mutex_);
        const auto [it, is_new] = plot_ids_.try_emplace(name, static_cast<int>(plot_ids_.size()));
        if (is_new)
            new_plots_.push_back(name);
        id = it->second;
    }
    ByteWriter bytes;
    bytes.bytes.reserve(sizeof(std::int32_t) + sizeof(double) * (n + 1));
    bytes.value(static_cast<std::int32_t>(id));
    bytes.value(time);
    bytes.raw(values, n * sizeof(double));
    add_event(RecordedEvent::Type::PLOT, bytes.bytes.data(), bytes.bytes.size());
}

void StateRecorder::add_drawings(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    drawings_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_smokes(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    smokes_.push_back({head_, std::move(bytes)});
    has_smokes_ = true;
}

void StateRecorder::add_vectors(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    vectors_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_texts(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    texts_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_zones(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    zones_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_ghosts(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    ghosts_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_inks(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    inks_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_layers(std::vector<char> bytes)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    layers_.push_back({head_, std::move(bytes)});
}

void StateRecorder::add_points(const std::string& name, const PointDataPtr& points)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    points_.push_back({head_, name, points});
}

void StateRecorder::finish()
{
    if (!finished_)
    {
        finishing_ = true;
        wake_up_.notify_one();
        thread_.join();
        finished_ = true;
    }
    if (failed_)
        throw std::runtime_error("The simulation was not recorded in \"" + file_ + "\": " + error_);
}

void StateRecorder::_run()
{
    auto release_model = [this]() {
        model_ = nullptr;
        model_written_ = true;
        model_written_.notify_all();
    };
    try
    {
        if (is_first_model_)
        {
            out_.write(MAGIC, sizeof(MAGIC));
            _write_block("HEAD", header_);
        }
        else
        {
            const auto end = out_.tellp();
            out_.seekp(MAGIC_NAME);
            out_.put(MAGIC_SEVERAL_MODELS);
            out_.seekp(end);
            ByteWriter bytes;
            bytes.value(static_cast<std::int64_t>(tail_));
            bytes.value(static_cast<std::int32_t>(layout_.size));
            _write_block("NEXT", bytes.bytes);
        }
        _write_model();
        release_model();
        while (!finishing_)
        {
            {
                std::unique_lock<std::mutex> lock(events_mutex_);
                wake_up_.wait_for(lock, std::chrono::milliseconds(10));
            }
            _write_steps(false);
        }
        _write_steps(true, !changing_model_);
        if (changing_model_)
            return;
        out_.close();
        if (!out_)
            throw std::runtime_error("the disk is full, or it cannot be written.");
    }
    catch (const std::exception& e)
    {
        error_ = e.what();
        failed_ = true;
        release_model();
    }
}

void StateRecorder::_write_block(const char* type, const std::vector<char>& bytes)
{
    const std::uint64_t size = bytes.size();
    out_.write(type, 4);
    out_.write(reinterpret_cast<const char*>(&size), sizeof(size));
    out_.write(bytes.data(), static_cast<std::streamsize>(size));
    if (!out_)
        throw std::runtime_error("the disk is full, or it cannot be written.");
}

void StateRecorder::_write_model()
{
    const Model model = model_();
    {
        // It must have the same elements, in the same order, when it is loaded again
        CompiledModel compiled;
        compile_model(model, compiled);
        ByteReader reader(arrays_);
        reader.value<std::int32_t>();
        const std::string names = reader.text();
        std::array<long, 7> sizes;
        for (long& size : sizes)
            size = static_cast<long>(reader.value<std::int64_t>());
        if (!same_elements(compiled.model, names, sizes))
            throw std::runtime_error("the elements of the model change when it is saved and loaded again.");
    }
    ByteWriter bytes;
    bytes.text(model.name);
    bytes.text(model.xml);
    bytes.value(static_cast<std::uint64_t>(model.assets.size()));
    for (const auto& [name, content] : model.assets)
    {
        bytes.text(name);
        bytes.value(static_cast<std::uint64_t>(content.size()));
        bytes.raw(content.data(), content.size());
    }
    _write_block("MODL", bytes.bytes);
    _write_block("ARRY", arrays_);
    out_.flush();
    arrays_ = {};
}

void StateRecorder::_write_steps(const bool& all, const bool& is_end)
{
    static constexpr double MAX_BLOCK_BYTES = 4E6, MAX_BLOCK_ROWS = 256;
    const std::size_t n = static_cast<std::size_t>(layout_.size);
    const long block_rows = static_cast<long>(std::max(1.0, std::min(MAX_BLOCK_ROWS, MAX_BLOCK_BYTES / (sizeof(double) * n))));
    // About a second at most is lost if the program crashes
    const long enough = all ? 1 : std::min(block_rows, std::max(1L, std::lround(1 / timestep_)));

    // First the steps and then the events: those of the steps read here are already in the list
    const long head = head_.load(std::memory_order_acquire);
    std::vector<Drawings> drawings, smokes, vectors, texts, zones, ghosts, layers, inks;
    std::vector<Points> clouds;
    std::vector<std::string> plots;
    {
        std::lock_guard<std::mutex> lock(events_mutex_);
        for (RecordedEvent& e : events_)
            waiting_.push_back(std::move(e));
        events_.clear();
        events_size_ = 0;
        drawings.swap(drawings_);
        smokes.swap(smokes_);
        vectors.swap(vectors_);
        texts.swap(texts_);
        zones.swap(zones_);
        ghosts.swap(ghosts_);
        layers.swap(layers_);
        inks.swap(inks_);
        clouds.swap(points_);
        plots.swap(new_plots_);
    }
    for (const Drawings& d : drawings)
    {
        ByteWriter bytes;
        bytes.value(static_cast<std::int64_t>(d.step));
        bytes.raw(d.bytes.data(), d.bytes.size());
        _write_block("DRAW", bytes.bytes);
    }
    for (const auto& [type, list] : {std::pair("SMOK", &smokes), std::pair("VECT", &vectors), std::pair("TEXT", &texts),
                                     std::pair("ZONE", &zones), std::pair("GHST", &ghosts), std::pair("LAYR", &layers),
                                     std::pair("INKS", &inks)})
    {
        // Together, as they can change at every step
        ByteWriter bytes;
        for (const Drawings& s : *list)
        {
            bytes.value(static_cast<std::int64_t>(s.step));
            bytes.value(static_cast<std::uint64_t>(s.bytes.size()));
            bytes.raw(s.bytes.data(), s.bytes.size());
        }
        if (!list->empty())
            _write_block(type, bytes.bytes);
    }
    for (const Points& c : clouds)
    {
        ByteWriter bytes;
        bytes.value(static_cast<std::int64_t>(c.step));
        bytes.text(c.name);
        write_points(bytes, *c.points);
        _write_block("CLUD", bytes.bytes);
    }
    if (!plots.empty())
    {
        ByteWriter bytes;
        for (const std::string& name : plots)
            bytes.text(name);
        _write_block("NAME", bytes.bytes);
    }

    std::vector<double> before(n);
    std::vector<unsigned char> changed((n + 7) / 8);
    bool written = false;
    while (head - tail_ >= enough || (is_end && !waiting_.empty()))
    {
        const long first = tail_;
        const long count = std::min(block_rows, head - first);
        const bool last = is_end && first + count == head;
        ByteWriter bytes;
        bytes.value(static_cast<std::int64_t>(first));
        bytes.value(static_cast<std::int64_t>(count));
        bytes.value(static_cast<std::uint64_t>(last_frames_.size()));
        bytes.raw(last_frames_.data(), last_frames_.size());

        // Of each step, only the values that changed: those of the first one, from zero
        std::fill(before.begin(), before.end(), 0);
        for (long step = first; step < first + count; step++)
        {
            const double* row = rows_.get() + (static_cast<std::size_t>(step) % capacity_) * n;
            const std::size_t start = bytes.bytes.size();
            bytes.bytes.resize(start + changed.size() + n * sizeof(double));
            char* p = bytes.bytes.data() + start + changed.size();
            std::fill(changed.begin(), changed.end(), 0);
            for (std::size_t i = 0; i < n; i++)
                if (std::memcmp(&row[i], &before[i], sizeof(double)) != 0)
                {
                    changed[i / 8] |= static_cast<unsigned char>(1 << (i % 8));
                    std::memcpy(p, &row[i], sizeof(double));
                    p += sizeof(double);
                    before[i] = row[i];
                }
            std::copy(changed.begin(), changed.end(), bytes.bytes.data() + start);
            bytes.bytes.resize(static_cast<std::size_t>(p - bytes.bytes.data()));
        }
        tail_.store(first + count, std::memory_order_release);

        std::size_t used = 0;
        for (; used < waiting_.size() && (last || waiting_[used].step < first + count); used++)
        {
            const RecordedEvent& e = waiting_[used];
            bytes.value(static_cast<std::uint8_t>(e.type));
            bytes.value(static_cast<std::int64_t>(e.step));
            bytes.value(static_cast<std::uint64_t>(e.bytes.size()));
            bytes.raw(e.bytes.data(), e.bytes.size());
            if (e.type == RecordedEvent::Type::FRAMES)
                last_frames_ = e.bytes;
        }
        waiting_.erase(waiting_.begin(), waiting_.begin() + static_cast<std::ptrdiff_t>(used));
        _write_block("STEP", bytes.bytes);
        written = true;
    }
    if (written)
        out_.flush();
}

//--------------------------------------------------------------------------------------------------
// StateRecording
//--------------------------------------------------------------------------------------------------

StateRecording::StateRecording(const std::string& file) : file_(file)
{
    in_.open(file, std::ios::binary);
    if (!in_)
        throw std::runtime_error("Failed to open the file \"" + file + "\".");
    in_.seekg(0, std::ios::end);
    const std::uint64_t end = static_cast<std::uint64_t>(in_.tellg());
    char magic[sizeof(MAGIC)] = {};
    in_.seekg(0);
    in_.read(magic, sizeof(magic));
    if (!in_ || std::memcmp(magic, MAGIC, MAGIC_NAME) != 0)
        throw std::runtime_error("The file \"" + file + "\" is not a recording of a simulation (see "
                                 "start_state_recording()).");

    // How much there is of each thing before a model that has no steps
    auto sizes = [this]() {
        std::vector<std::size_t> sizes;
        for (const auto* list : {&drawings_, &smokes_, &vectors_, &texts_, &zones_, &ghosts_, &layers_})
            sizes.push_back(list->size());
        sizes.push_back(inks_.size());
        return sizes;
    };
    std::vector<std::vector<std::size_t>> sizes_before;  // of each model

    // Where the blocks are. An incomplete one at the end is ignored.
    for (std::uint64_t offset = sizeof(MAGIC); offset + BLOCK_HEADER <= end;)
    {
        const std::vector<char> header_bytes = _read(offset, BLOCK_HEADER);
        const std::string type(header_bytes.data(), 4);
        std::uint64_t size;
        std::memcpy(&size, header_bytes.data() + 4, sizeof(size));
        offset += BLOCK_HEADER;
        if (size > end - offset)
            break;
        if (type == "HEAD")
        {
            const std::vector<char> bytes = _read(offset, size);
            ByteReader reader(bytes);
            mujoco_version_ = reader.value<std::int32_t>();
            timestep_ = reader.value<double>();
            models_ = {{0, reader.value<std::int32_t>()}};
            sizes_before = {sizes()};
            if (!reader.at_end())
            {
                library_version_ = reader.text();
                library_commit_ = reader.text();
            }
            if (magic[MAGIC_NAME] != MAGIC[MAGIC_NAME] && magic[MAGIC_NAME] != MAGIC_SEVERAL_MODELS)
                _throw_other_version("the format of the file is another one");
        }
        else if (models_.empty())
            break;
        else if (type == "NEXT")
        {
            const std::vector<char> bytes = _read(offset, size);
            ByteReader reader(bytes);
            const long first = static_cast<long>(reader.value<std::int64_t>());
            if (first != steps_)
                throw std::runtime_error("The recording \"" + file + "\" is damaged.");
            models_.push_back({first, reader.value<std::int32_t>()});
            sizes_before.push_back(sizes());
        }
        else if (type == "MODL")
        {
            models_.back().offset = offset;
            models_.back().size = size;
        }
        else if (type == "ARRY")
        {
            models_.back().arrays_offset = offset;
            models_.back().arrays_size = size;
        }
        else if (type == "NAME")
        {
            const std::vector<char> bytes = _read(offset, size);
            for (ByteReader reader(bytes); !reader.at_end();)
                plots_.push_back(reader.text());
        }
        else if (type == "DRAW")
        {
            const std::vector<char> bytes = _read(offset, sizeof(std::int64_t));
            drawings_.push_back({offset + bytes.size(), size - bytes.size(),
                                 static_cast<long>(ByteReader(bytes).value<std::int64_t>())});
        }
        else if (type == "CLUD")
        {
            // Only the step and the name: the points can be many
            const std::uint64_t first = sizeof(std::int64_t) + sizeof(std::uint64_t);
            const std::vector<char> sizes = _read(offset, std::min(size, first));
            ByteReader reader(sizes);
            const long step = static_cast<long>(reader.value<std::int64_t>());
            const std::uint64_t length = reader.value<std::uint64_t>();
            if (length > size - first)
                throw std::runtime_error("The recording is damaged.");
            const std::vector<char> name = _read(offset + first, length);
            points_[std::string(name.begin(), name.end())].push_back({offset + first + length, size - first - length, step});
        }
        else if (type == "SMOK" || type == "VECT" || type == "TEXT" || type == "ZONE" || type == "GHST" || type == "LAYR")
        {
            const std::vector<char> bytes = _read(offset, size);
            for (ByteReader reader(bytes); !reader.at_end();)
            {
                const long step = static_cast<long>(reader.value<std::int64_t>());
                const std::uint64_t length = reader.value<std::uint64_t>();
                (type == "SMOK" ? smokes_ : type == "VECT" ? vectors_ : type == "TEXT" ? texts_ : type == "ZONE" ? zones_
                 : type == "GHST" ? ghosts_ : layers_)
                    .push_back({offset + size - reader.left(), length, step});
                reader.raw(length);
            }
        }
        else if (type == "INKS")
        {
            const std::vector<char> bytes = _read(offset, size);
            for (ByteReader reader(bytes); !reader.at_end();)
            {
                const long step = static_cast<long>(reader.value<std::int64_t>());
                const std::uint64_t length = reader.value<std::uint64_t>();
                const char* ink = reader.raw(length);
                inks_.push_back({step, std::vector<char>(ink, ink + length)});
            }
        }
        else if (type == "STEP")
        {
            const std::vector<char> bytes = _read(offset, 2 * sizeof(std::int64_t));
            ByteReader reader(bytes);
            const long first = static_cast<long>(reader.value<std::int64_t>());
            const long count = static_cast<long>(reader.value<std::int64_t>());
            if (first != steps_ || count < 0)
                throw std::runtime_error("The recording \"" + file + "\" is damaged.");
            blocks_.push_back({offset, size, first, count, models_.back().row_size});
            steps_ += count;
        }
        offset += size;
    }
    // An object was cut after the last step: what was drawn then is of a model that is never shown
    while (models_.size() > 1 && models_.back().first >= steps_)
    {
        std::size_t k = 0;
        for (auto* list : {&drawings_, &smokes_, &vectors_, &texts_, &zones_, &ghosts_, &layers_})
            list->resize(sizes_before.back()[k++]);
        inks_.resize(sizes_before.back()[k]);
        models_.pop_back();
        sizes_before.pop_back();
    }
    const bool is_complete = !models_.empty() && std::all_of(models_.begin(), models_.end(), [](const RecordedModel& m) {
        return m.arrays_size > 0 && m.row_size > 0; });
    if (!is_complete || !(timestep_ > 0))
        throw std::runtime_error("The recording \"" + file + "\" is not complete: it does not have its model.");
    if (steps_ == 0)
        throw std::runtime_error("The recording \"" + file + "\" has no steps.");
}

void StateRecording::_throw_other_version(const std::string& reason) const
{
    std::string recorded = library_version_.empty() ? "1.10.4 or an older one (" : library_version_ + " (";
    if (!library_commit_.empty())
        recorded += "commit " + library_commit_ + ", ";
    recorded += mujoco_name(mujoco_version_) + ")";
    throw std::runtime_error("The recording \"" + file_ + "\" cannot be replayed with this version of mujoco_stage, "
                             MUJOCO_STAGE_VERSION " (" + mujoco_name(mj_version()) + "): " + reason
                             + ". Use the version that recorded it: " + recorded + ".");
}

std::vector<char> StateRecording::_read(const std::uint64_t& offset, const std::uint64_t& size) const
{
    std::vector<char> bytes(size);
    in_.clear();
    in_.seekg(static_cast<std::streamoff>(offset));
    in_.read(bytes.data(), static_cast<std::streamsize>(size));
    if (!in_)
        throw std::runtime_error("Failed to read the recording \"" + file_ + "\".");
    return bytes;
}

int StateRecording::model_index(const long& step) const
{
    const auto next = std::upper_bound(models_.begin(), models_.end(), step,
                                       [](const long& s, const RecordedModel& m) { return s < m.first; });
    return static_cast<int>(next - models_.begin()) - 1;
}

Model StateRecording::model(const int& index) const
{
    const std::vector<char> bytes = _read(models_[index].offset, models_[index].size);
    ByteReader reader(bytes);
    Model model;
    model.name = reader.text();
    model.xml = reader.text();
    const std::uint64_t files = reader.value<std::uint64_t>();
    for (std::uint64_t i = 0; i < files; i++)
    {
        std::vector<unsigned char>& content = model.assets[reader.text()];
        const std::uint64_t size = reader.value<std::uint64_t>();
        const char* data = reader.raw(size);
        content.assign(data, data + size);
    }
    return model;
}

void StateRecording::compile(CompiledModel& compiled, const int& index) const
{
    try
    {
        compile_model(model(index), compiled);
    }
    catch (const std::exception& e)
    {
        _throw_other_version(e.what());
    }
    const std::vector<char> bytes = _read(models_[index].arrays_offset, models_[index].arrays_size);
    ByteReader reader(bytes);
    reader.value<std::int32_t>();
    const std::string names = reader.text();
    std::array<long, 7> sizes;
    for (long& size : sizes)
        size = static_cast<long>(reader.value<std::int64_t>());
    if (!same_elements(compiled.model, names, sizes) || RowLayout(compiled.model).size != models_[index].row_size)
        _throw_other_version("its model has other elements");
    if (mujoco_version_ != mj_version())
        return;  // the arrays can have another meaning
    std::map<std::string, std::pair<const char*, std::uint64_t>> arrays;
    while (!reader.at_end())
    {
        const std::string name = reader.text();
        const std::uint64_t size = reader.value<std::uint64_t>();
        arrays[name] = {reader.raw(size), size};
    }
    for_each_array(compiled.model, [&](const char* name, const void* data, const std::size_t& size) {
        const auto it = arrays.find(name);
        if (it != arrays.end() && it->second.second == size)
            std::memcpy(const_cast<void*>(data), it->second.first, size);
    });
}

const StateRecording::Decoded& StateRecording::_block_of(const long& step)
{
    const auto next = std::upper_bound(blocks_.begin(), blocks_.end(), step,
                                       [](const long& s, const Block& b) { return s < b.first; });
    const int index = std::max(0, static_cast<int>(next - blocks_.begin()) - 1);
    for (int i = 0; i < 2; i++)
        if (cache_[i].block == index)
        {
            last_used_ = i;
            return cache_[i];
        }

    last_used_ = 1 - last_used_;
    Decoded& decoded = cache_[last_used_];
    decoded.block = -1;
    const Block& block = blocks_[index];
    const std::vector<char> bytes = _read(block.offset, block.size);
    ByteReader reader(bytes);
    reader.raw(2 * sizeof(std::int64_t));
    const std::uint64_t frames_size = reader.value<std::uint64_t>();
    const char* frames = reader.raw(frames_size);
    decoded.frames.assign(frames, frames + frames_size);
    decoded.has_frames = frames_size > 0;

    const std::size_t n = static_cast<std::size_t>(block.row_size);
    decoded.rows.assign(n * static_cast<std::size_t>(block.count), 0);
    for (long k = 0; k < block.count; k++)
    {
        double* row = decoded.rows.data() + n * static_cast<std::size_t>(k);
        if (k > 0)
            std::copy(row - n, row, row);
        const unsigned char* changed = reinterpret_cast<const unsigned char*>(reader.raw((n + 7) / 8));
        for (std::size_t i = 0; i < n; i++)
            if (changed[i / 8] & (1 << (i % 8)))
                row[i] = reader.value<double>();
    }
    decoded.events.clear();
    while (!reader.at_end())
    {
        RecordedEvent& e = decoded.events.emplace_back();
        e.type = static_cast<RecordedEvent::Type>(reader.value<std::uint8_t>());
        e.step = static_cast<long>(reader.value<std::int64_t>());
        const std::uint64_t size = reader.value<std::uint64_t>();
        const char* data = reader.raw(size);
        e.bytes.assign(data, data + size);
    }
    decoded.block = index;
    return decoded;
}

const double* StateRecording::row(const long& step)
{
    const Decoded& decoded = _block_of(step);
    const Block& block = blocks_[decoded.block];
    return decoded.rows.data() + static_cast<std::size_t>(block.row_size) * static_cast<std::size_t>(step - block.first);
}

std::vector<const RecordedEvent*> StateRecording::events(const long& step)
{
    std::vector<const RecordedEvent*> events;
    const std::vector<RecordedEvent>& all = _block_of(step).events;
    for (auto it = std::lower_bound(all.begin(), all.end(), step,
                                    [](const RecordedEvent& e, const long& s) { return e.step < s; });
         it != all.end() && it->step == step; ++it)
        events.push_back(&*it);
    return events;
}

const std::vector<char>* StateRecording::frames(const long& step)
{
    const Decoded& decoded = _block_of(step);
    const std::vector<char>* frames = decoded.has_frames ? &decoded.frames : nullptr;
    for (const RecordedEvent& e : decoded.events)
    {
        if (e.step > step)
            break;
        if (e.type == RecordedEvent::Type::FRAMES)
            frames = &e.bytes;
    }
    return frames;
}

int StateRecording::_index_of(const std::vector<DrawingsBlock>& blocks, const long& step)
{
    const auto next = std::upper_bound(blocks.begin(), blocks.end(), step,
                                       [](const long& s, const DrawingsBlock& b) { return s < b.step; });
    return static_cast<int>(next - blocks.begin()) - 1;
}

int StateRecording::drawings_index(const long& step) const { return _index_of(drawings_, step); }
int StateRecording::smokes_index(const long& step) const { return _index_of(smokes_, step); }
int StateRecording::vectors_index(const long& step) const { return _index_of(vectors_, step); }
int StateRecording::texts_index(const long& step) const { return _index_of(texts_, step); }
int StateRecording::zones_index(const long& step) const { return _index_of(zones_, step); }
int StateRecording::ghosts_index(const long& step) const { return _index_of(ghosts_, step); }
int StateRecording::inks_index(const long& step) const
{
    const auto next = std::upper_bound(inks_.begin(), inks_.end(), step, [](const long& s, const InkBlock& b) { return s < b.step; });
    return static_cast<int>(next - inks_.begin()) - 1;
}
int StateRecording::layers_index(const long& step) const { return _index_of(layers_, step); }

int StateRecording::points_index(const std::string& name, const long& step) const
{
    const auto it = points_.find(name);
    return it == points_.end() ? -1 : _index_of(it->second, step);
}

PointDataPtr StateRecording::points(const std::string& name, const int& index) const
{
    const DrawingsBlock& block = points_.at(name).at(index);
    const std::vector<char> bytes = _read(block.offset, block.size);
    ByteReader reader(bytes);
    return read_points(reader);
}

std::vector<char> StateRecording::drawings(const int& index) const
{
    return _read(drawings_[index].offset, drawings_[index].size);
}

std::vector<char> StateRecording::smokes(const int& index) const
{
    return _read(smokes_[index].offset, smokes_[index].size);
}

std::vector<char> StateRecording::vectors(const int& index) const
{
    return _read(vectors_[index].offset, vectors_[index].size);
}

std::vector<char> StateRecording::texts(const int& index) const
{
    return _read(texts_[index].offset, texts_[index].size);
}

std::vector<char> StateRecording::zones(const int& index) const
{
    return _read(zones_[index].offset, zones_[index].size);
}

std::vector<char> StateRecording::ghosts(const int& index) const
{
    return _read(ghosts_[index].offset, ghosts_[index].size);
}

std::vector<char> StateRecording::layers(const int& index) const
{
    return _read(layers_[index].offset, layers_[index].size);
}

//--------------------------------------------------------------------------------------------------
// CSV
//--------------------------------------------------------------------------------------------------

namespace
{
/**
 * @brief CsvFile writes numbers with all their digits, and with a decimal point whatever the language of the program.
 */
class CsvFile
{
public:
    explicit CsvFile(const std::string& file) : file_(file), out_(file, std::ios::binary)
    {
        if (!out_)
            throw std::runtime_error("Failed to create the file \"" + file + "\".");
    }
    void text(const std::string& name)  // in quotes, as it can have commas
    {
        _separate();
        line_ += '"';
        for (const char c : name)
            line_ += c == '"' ? "\"\"" : std::string(1, c);
        line_ += '"';
    }
    void number(const double& value)  // empty, if there is no value
    {
        _separate();
        if (!std::isfinite(value))
            return;
        char digits[32];
        line_.append(digits, std::to_chars(digits, digits + sizeof(digits), value).ptr);
    }
    void end_line()
    {
        line_ += '\n';
        is_first_ = true;
        if (line_.size() > (1 << 20))
            _write();
    }
    void close()
    {
        _write();
        out_.close();
        _check();
    }

private:
    std::string file_;
    std::ofstream out_;
    std::string line_;
    bool is_first_ = true;

    void _separate()
    {
        if (!is_first_)
            line_ += ',';
        is_first_ = false;
    }
    void _write()
    {
        out_.write(line_.data(), static_cast<std::streamsize>(line_.size()));
        line_.clear();
        _check();
    }
    void _check() const
    {
        if (!out_)
            throw std::runtime_error("Failed to write the file \"" + file_ + "\".");
    }
};

const char* name_of(const mjModel* m, const mjtObj& type, const int& id)
{
    const char* name = mj_id2name(m, type, id);
    return name ? name : "";
}
}

void export_recording(const std::string& recording, const std::string& file,
                      const Simulator::RecordedSignals& signals)
{
    if (signals.every < 1)
        throw std::invalid_argument("The steps between rows (every) must be at least 1.");
    StateRecording source(recording);

    // The columns of each model (it has several ones if an object was cut), and where their values are after each step
    struct Part
    {
        CompiledModel compiled;
        std::unique_ptr<RowLayout> layout;
        std::unique_ptr<mjData, void (*)(mjData*)> data{nullptr, mj_deleteData};
        std::vector<std::string> names;
        std::map<std::string, const double*> columns;
        std::vector<std::pair<int, std::array<double, 4>>> site_quats;  // MuJoCo gives a matrix
        bool compute = false;  // something that is not in the state
    };
    const bool everything = signals.joints.empty() && signals.sensors.empty() && signals.bodies.empty()
                            && signals.sites.empty() && signals.plots.empty();
    std::set<std::pair<std::string, std::string>> found;  // what was asked and exists, with its type
    auto read_part = [&](Part& part, const int& index) {
        source.compile(part.compiled, index);
        mjModel* m = part.compiled.model;
        part.layout = std::make_unique<RowLayout>(m);
        part.data.reset(mj_makeData(m));
        mjData* d = part.data.get();
        if (!d)
            throw std::runtime_error("Failed to allocate the data of the model.");
        auto add_value = [&](const std::string& name, const double* value) {
            part.names.push_back(name);
            part.columns.emplace(name, value);
        };
        auto add = [&](const std::string& name, const std::vector<const char*>& parts, const double* values) {
            for (std::size_t i = 0; i < parts.size(); i++)
                add_value(name + parts[i], values + i);
        };

        // A free joint has rarely a name: then it has that of its body
        std::vector<std::string> joint_names;
        for (int j = 0; j < m->njnt; j++)
        {
            std::string name = name_of(m, mjOBJ_JOINT, j);
            if (name.empty() && m->jnt_type[j] == mjJNT_FREE)
                name = name_of(m, mjOBJ_BODY, m->jnt_bodyid[j]);
            joint_names.push_back(name.empty() ? "joint " + std::to_string(j) : name);
        }
        for (const std::string& name : everything ? joint_names : signals.joints)
        {
            const auto it = std::find(joint_names.begin(), joint_names.end(), name);
            if (it == joint_names.end())
                continue;
            found.emplace("joint", name);
            const int j = static_cast<int>(it - joint_names.begin());
            const double* q = d->qpos + m->jnt_qposadr[j];
            const double* q_dot = d->qvel + m->jnt_dofadr[j];
            if (m->jnt_type[j] == mjJNT_FREE)
            {
                add(name, {".x", ".y", ".z", ".qw", ".qx", ".qy", ".qz"}, q);
                add(name, {".vx", ".vy", ".vz", ".wx", ".wy", ".wz"}, q_dot);
                continue;
            }
            if (m->jnt_type[j] == mjJNT_BALL)
            {
                add(name, {".qw", ".qx", ".qy", ".qz"}, q);
                add(name, {".wx", ".wy", ".wz"}, q_dot);
                continue;
            }
            add(name, {".position"}, q);
            add(name, {".velocity"}, q_dot);
            for (int a = 0; a < m->nu; a++)
                if ((m->actuator_trntype[a] == mjTRN_JOINT || m->actuator_trntype[a] == mjTRN_JOINTINPARENT)
                    && m->actuator_trnid[2 * a] == j)
                {
                    add(name, {".command"}, d->ctrl + a);
                    add(name, {".force"}, d->qfrc_actuator + m->jnt_dofadr[j]);
                    part.compute = true;
                    break;
                }
        }
        std::vector<std::string> sensor_names;
        for (int s = 0; s < m->nsensor; s++)
        {
            const std::string name = name_of(m, mjOBJ_SENSOR, s);
            sensor_names.push_back(name.empty() ? "sensor " + std::to_string(s) : name);
        }
        for (const std::string& name : everything ? sensor_names : signals.sensors)
        {
            const auto it = std::find(sensor_names.begin(), sensor_names.end(), name);
            if (it == sensor_names.end())
                continue;
            found.emplace("sensor", name);
            const int s = static_cast<int>(it - sensor_names.begin());
            for (int i = 0; i < m->sensor_dim[s]; i++)
                add_value(m->sensor_dim[s] == 1 ? name : name + "[" + std::to_string(i) + "]", d->sensordata + m->sensor_adr[s] + i);
            part.compute = true;
        }
        const std::vector<const char*> position = {".x", ".y", ".z"}, rotation = {".qw", ".qx", ".qy", ".qz"};
        for (const std::string& name : signals.bodies)
        {
            const int body = mj_name2id(m, mjOBJ_BODY, name.c_str());
            if (body < 0)
                continue;
            found.emplace("body", name);
            add(name, position, d->xpos + 3 * body);
            add(name, rotation, d->xquat + 4 * body);
            part.compute = true;
        }
        part.site_quats.reserve(signals.sites.size());
        for (const std::string& name : signals.sites)
        {
            const int site = mj_name2id(m, mjOBJ_SITE, name.c_str());
            if (site < 0)
                continue;
            found.emplace("site", name);
            part.site_quats.push_back({site, {}});
            add(name, position, d->site_xpos + 3 * site);
            add(name, rotation, part.site_quats.back().second.data());
            part.compute = true;
        }
    };
    std::vector<Part> parts(static_cast<std::size_t>(source.models()));
    std::vector<std::string> columns;  // of all of them, in the order in which they appear
    std::set<std::string> known;
    for (int index = source.model_index(0); index < source.models(); index++)
    {
        read_part(parts[index], index);
        for (const std::string& name : parts[index].names)
            if (known.insert(name).second || source.models() == 1)
                columns.push_back(name);
    }
    auto unknown = [](const std::string& what, const std::string& name) {
        return std::invalid_argument("There is no " + what + " \"" + name + "\" in the recording.");
    };
    for (const auto& [what, names] : {std::pair("joint", &signals.joints), std::pair("sensor", &signals.sensors),
                                      std::pair("body", &signals.bodies), std::pair("site", &signals.sites)})
        for (const std::string& name : *names)
            if (!found.count({what, name}))
                throw unknown(what, name);

    // The signals of the program: their last value at each step. How many values they have is only known from the first one.
    std::vector<std::vector<double>> plots(source.plots().size());
    for (const std::string& name : signals.plots)
        if (std::find(source.plots().begin(), source.plots().end(), name) == source.plots().end())
            throw unknown("signal of the program", name);
    auto wanted = [&](const std::size_t& id) {
        return everything || std::find(signals.plots.begin(), signals.plots.end(), source.plots()[id]) != signals.plots.end();
    };
    std::size_t missing = 0;
    for (std::size_t id = 0; id < plots.size(); id++)
        missing += wanted(id) ? 1 : 0;
    auto read_plots = [&](const long& step, const bool& only_sizes) {
        for (const RecordedEvent* e : source.events(step))
        {
            if (e->type == RecordedEvent::Type::CLEAR && !only_sizes)
                for (std::vector<double>& values : plots)
                    std::fill(values.begin(), values.end(), std::numeric_limits<double>::quiet_NaN());
            if (e->type != RecordedEvent::Type::PLOT)
                continue;
            ByteReader reader(e->bytes);
            const std::size_t id = static_cast<std::size_t>(reader.value<std::int32_t>());
            reader.value<double>();
            const std::size_t n = reader.left() / sizeof(double);
            if (id >= plots.size() || !wanted(id))
                continue;
            if (only_sizes)
            {
                missing -= plots[id].empty() ? 1 : 0;
                if (plots[id].size() < n)
                    plots[id].assign(n, std::numeric_limits<double>::quiet_NaN());
                continue;
            }
            std::fill(plots[id].begin(), plots[id].end(), std::numeric_limits<double>::quiet_NaN());
            for (std::size_t i = 0; i < std::min(n, plots[id].size()); i++)
                plots[id][i] = reader.value<double>();
        }
    };
    for (long step = 0; step <= source.steps() && missing > 0; step++)
        read_plots(step, true);

    CsvFile csv(file);
    csv.text("time");
    for (const std::string& column : columns)
        csv.text(column);
    for (std::size_t id = 0; id < plots.size(); id++)
        for (std::size_t i = 0; i < plots[id].size(); i++)
            csv.text(plots[id].size() == 1 ? source.plots()[id] : source.plots()[id] + "[" + std::to_string(i) + "]");
    csv.end_line();
    const Part* current = nullptr;
    std::vector<const double*> values;  // of the columns, or null if they are not in this model
    for (long step = 0; step < source.steps(); step++)
    {
        if (!plots.empty())
            read_plots(step, false);
        if (step % signals.every != 0)
            continue;
        Part& part = parts[source.model_index(step)];
        if (&part != current)
        {
            current = &part;
            values.clear();
            for (const std::string& column : columns)
            {
                const auto it = part.columns.find(column);
                values.push_back(it == part.columns.end() ? nullptr : it->second);
            }
        }
        mjModel* m = part.compiled.model;
        mjData* d = part.data.get();
        apply_row(m, d, *part.layout, source.row(step));
        if (part.compute)
            mj_forward(m, d);  // the forces, the sensors and the poses of this state
        for (auto& [site, quat] : part.site_quats)
            mju_mat2Quat(quat.data(), d->site_xmat + 9 * site);
        csv.number(d->time);
        for (const double* value : values)
            csv.number(value ? *value : std::numeric_limits<double>::quiet_NaN());
        for (const std::vector<double>& plot : plots)
            for (const double& value : plot)
                csv.number(value);
        csv.end_line();
    }
    csv.close();
}

}  // namespace mujoco_stage
