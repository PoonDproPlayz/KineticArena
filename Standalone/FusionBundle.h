#pragma once

#include <mujoco/mujoco.h>
#include <SDL3/SDL.h>
#include <array>
#include <cstdint>
#include <filesystem>
#include <future>
#include <mutex>
#include <map>
#include <string>
#include <utility>
#include <vector>

enum class AssemblyKind { Frame, Fixed, LeftWheel, RightWheel, Weapon, GravityFork };
enum class DriveLayout { TwoWheel, FourWheel };
enum class MotorType { Brushless, Brushed };
enum class MotorSpeedInput { Kv, RatedRpmAtVoltage };
enum class PartMassMode { Fusion, Manual, Printed };
enum class PrintInfillPattern { Grid, Rectilinear, Triangles, Gyroid, Honeycomb, Cubic, Lightning };

struct PrintProfile {
  std::string name = "PLA 0.20 mm";
  double layer_height_mm = 0.20;
  double first_layer_height_mm = 0.24;
  double line_width_mm = 0.45;
  int wall_loops = 3;
  int top_layers = 4;
  int bottom_layers = 4;
  double top_surface_density_percent = 100.0;
  double bottom_surface_density_percent = 100.0;
  double infill_density_percent = 20.0;
  PrintInfillPattern infill_pattern = PrintInfillPattern::Grid;
  // Pattern-dependent extrusion volume varies between slicers. This multiplier
  // is an editable correction to the nominal infill percentage.
  double infill_usage_multiplier = 1.0;
  double flow_ratio_percent = 100.0;
};

struct MotorSpec {
  bool enabled = false;
  MotorType type = MotorType::Brushless;
  MotorSpeedInput speed_input = MotorSpeedInput::Kv;
  int drive_group = 0;                // Wheel assemblies sharing one motor bank.
  bool couple_wheels = true;          // Constrain wheels sharing this physical drivetrain.
  double bearing_drag_torque_nm = 0.0;
  double aerodynamic_drag_nm_per_rad2 = 0.0;
  int motor_count = 1;
  double kv_rpm_per_volt = 0.0;
  double rated_rpm = 0.0;
  double rated_voltage = 0.0;
  double peak_current_a = 0.0;
  double phase_resistance_ohm = 0.0;  // Optional terminal-to-terminal resistance.
  double esc_current_limit_a = 0.0;  // Optional per-motor phase-current limit.
  double gear_ratio = 1.0;             // Motor revolutions per output revolution.
  std::string gear_ratio_text = "1:1"; // User-facing input:output form.
  double gearbox_efficiency = 1.0;    // Fraction, e.g. 0.9 for 90%.
};

double MotorNoLoadOutputRpm(const MotorSpec& motor, double battery_voltage);
double MotorKvRpmPerVolt(const MotorSpec& motor);
double MotorOutputTorque(const MotorSpec& motor, double battery_voltage,
                         double desired_output_speed, double actual_output_speed);
double MotorPhaseCurrent(const MotorSpec& motor, double battery_voltage,
                         double desired_output_speed, double actual_output_speed);
double BatteryLoadedVoltage(double nominal_voltage, double internal_resistance_ohm,
                            double estimated_pack_current_a);
double EstimateMotorSpinupSeconds(const MotorSpec& motor, double battery_voltage,
                                  double axis_inertia, double target_fraction = 0.9);

struct CadPart {
  std::string name;
  std::string file;
  std::filesystem::path absolute_file;
  std::vector<unsigned char> mesh_data;  // Present for bundles received in RAM.
  std::string render_file;
  std::filesystem::path absolute_render_file;
  std::vector<unsigned char> render_mesh_data;
  struct Texture {
    std::string role;
    std::string file;
    std::filesystem::path absolute_file;
    std::vector<unsigned char> data;
  };
  std::vector<Texture> textures;
  std::vector<std::string> occurrence_path;
  std::string material;
  std::string friction_source = "material estimate";
  std::string appearance;
  std::vector<std::string> material_properties;
  double density = 0.0;
  double mass = 0.0;
  double fusion_mass = 0.0;
  double volume_m3 = 0.0;
  double manual_mass = 0.0;
  PartMassMode mass_mode = PartMassMode::Fusion;
  PrintProfile print_profile;  // Applied, per-part snapshot; independent of the preset library.
  std::string print_profile_selection;  // Transient preset picker; not serialized.
  std::array<double, 3> build_axis_local{0, 0, 1};
  double printed_mass = 0.0;
  std::array<double, 3> printed_center_local{};
  std::array<double, 6> printed_inertia_tensor{};
  bool print_estimate_valid = false;
  std::string print_estimate_error;
  double friction = 0.6;
  double roughness = -1.0;
  double scale = 0.001;
  std::array<double, 3> position{};
  std::array<double, 4> rotation{1, 0, 0, 0};
  std::array<double, 4> color{0.7, 0.72, 0.75, 1};
  std::array<double, 3> min_bound{};
  std::array<double, 3> max_bound{};
  std::array<double, 3> center_of_mass{};
  std::array<double, 3> center_of_mass_local{};
  bool has_fusion_center_of_mass = false;
  // Centroidal inertia in the body's native Fusion frame, packed as
  // Ixx, Iyy, Izz, Ixy, Ixz, Iyz in kg*m^2.
  std::array<double, 6> fusion_inertia_tensor{};
  bool has_fusion_inertia_tensor = false;
  int assembly = 0;  // -1 excludes this body.
  bool preview_visible = true;
  bool collision_enabled = true;
  bool collision_only = false;  // Helper proxy contributes no mass or rendered geometry.
};

struct MemoryBundleAsset {
  std::string name;
  std::vector<unsigned char> bytes;
};

struct CadAssembly {
  std::string name;
  AssemblyKind kind = AssemblyKind::Fixed;
  std::array<double, 3> pivot{};
  std::array<double, 3> axis{0, 1, 0};
  // Passive fork hinge limits relative to the imported CAD pose.
  std::array<double, 2> fork_range_degrees{-90, 90};
  bool fork_collides_with_frame = true;
  // Zero disables the optional actuator failure trigger for this assembly.
  double impact_failure_threshold_n = 0.0;
  std::string wheel_position;
  MotorSpec motor;
};

class FusionBundle {
 public:
  ~FusionBundle();
  bool Load(const std::filesystem::path& manifest);
  bool ExportSessionPackage(std::vector<unsigned char>& package);
  bool LoadSessionPackage(const std::vector<unsigned char>& package);
  bool Save();
  bool Generate(std::filesystem::path& output, FusionBundle* opponent = nullptr);
  bool GenerateInMemory(std::string& xml, std::vector<MemoryBundleAsset>& assets,
                        FusionBundle* opponent = nullptr);
  bool GeneratePreview(std::filesystem::path& output);
  bool InjectArenaIntoMjcf(std::string& model_xml,
                           std::vector<MemoryBundleAsset>* assets = nullptr);
  bool SetForkCount(int count);
  bool AssemblyEnabled(int assembly) const;
  bool PartIncludedInSimulation(int part_index) const;
  DriveLayout WheelDriveLayout() const { return drive_layout_; }
  void SetWheelDriveLayout(DriveLayout layout);
  bool ShowAxisMarkers() const { return show_axis_markers_; }
  bool ShowCollisionHulls() const { return show_collision_hulls_; }
  void SetShowCollisionHulls(bool show) { show_collision_hulls_ = show; }
  const std::string& TwoWheelDriveAxle() const { return two_wd_axle_; }
  void SetTwoWheelDriveAxle(const std::string& axle);
  void Draw(SDL_Window* window, bool& load_requested, bool& apply_requested,
            bool model_build_busy = false);
  void DrawImporter(SDL_Window* window, bool& changed);
  void Clear();
  void DrawAxisSelectionControls();
  void SelectPart(int part_index);
  void UpdateHover(int part_index, const std::array<double, 3>& hit);
  bool SelectHoveredHole();
  bool PrintBedFacePicking() const { return print_bed_face_picking_; }
  void StartPrintBedFacePick(int part_index);
  bool SelectHoveredPrintBedFace();
  void CancelPrintBedFacePick();
  void ClearSelection() {
    selected_part_ = focus_part_request_ = -1;
    focus_frames_remaining_ = 0;
  }
  bool PreviewVisible(int part_index) const;
  bool AxisPicking() const { return axis_picking_; }
  void StartAxis(int assembly);
  bool AddAxisPoint(int part_index, const std::array<double, 3>& cad_point,
                    bool snap_to_mesh_edge = true);
  bool FinishAxis();
  void CancelAxis();
  int AxisPointCount() const { return int(axis_points_.size()); }
  int AxisAssembly() const { return axis_assembly_; }
  int AssemblyCount() const { return int(assemblies_.size()); }
  int ForkCount() const;
  int PartCount() const { return int(parts_.size()); }
  bool IsForkPart(int part_index) const;
  double EstimatedWeaponSpinupSeconds() const;
  const CadAssembly& Assembly(int index) const { return assemblies_.at(index); }
  const CadPart* PartAt(int part_index) const {
    return part_index >= 0 && part_index < int(parts_.size()) ? &parts_[part_index] : nullptr;
  }
  void PickEdge(int part_index, const std::array<double, 3>& cad_point);
  int SelectedPart() const { return selected_part_; }
  int HoveredPart() const { return hovered_part_; }
  int PartAssembly(int part_index) const {
    return part_index >= 0 && part_index < int(parts_.size()) ? parts_[part_index].assembly : -2;
  }
  size_t HoveredLoopPoints() const { return hovered_loop_.size(); }
  std::array<double, 3> PreviewCenter() const;
  std::array<double, 3> PreviewSize() const;
  double PreviewDistance() const;
  void BindControls(const mjModel* model, std::vector<std::pair<int, double>>& left,
                    std::vector<std::pair<int, double>>& right,
                    std::vector<int>& weapon, std::map<int, MotorSpec>& motor_models,
                    std::map<int, MotorSpec>& weapon_motor_models,
                    std::map<int, int>& manual_velocity_actuators,
                    double& battery_voltage, bool opponent = false) const;
  void BindImpactFailures(const mjModel* model,
                          std::map<int, double>& geom_thresholds,
                          std::map<int, int>& geom_actuators,
                          bool opponent = false) const;
  void PickFace(int part_index, const std::array<double, 3>& cad_point);
  void AddAxisMarkers(const mjModel* model, const mjData* data, mjvScene& scene,
                      bool opponent = false) const;
  void AddSetupAxisMarkers(mjvScene& scene,
                           std::array<double, 3> camera_position = {},
                           bool show_assembly_axes = true) const;
  bool HasBundle() const { return !parts_.empty(); }
  const std::string& Error() const { return error_; }
  bool IsMemoryLoaded() const { return memory_loaded_; }
  const std::filesystem::path& ManifestPath() const { return manifest_; }
  const std::string& DesignName() const { return design_name_; }
  void DiscardSessionMeshBuffers();
  const std::string& PickMessage() const { return pick_message_; }
  double& BatteryVoltage() { return battery_voltage_; }
  double BatteryInternalResistanceOhm() const { return battery_internal_resistance_ohm_; }
  double BotRotationDegrees() const { return bot_rotation_degrees_; }

 private:
  struct WeaponDragCalculationResult {
    int assembly_index = -1;
    uint64_t generation = 0;
    uint64_t input_signature = 0;
    double coefficient = 0.0;
    std::string error;
  };
  void StartWeaponDragCalculation(int assembly_index);
  void PollWeaponDragCalculation();
  void DrawPart(size_t index);
  void DrawTree(const std::vector<std::string>& parent);
  std::string SetupJson() const;
  std::array<double, 3> GroupCenter(int assembly) const;
  std::filesystem::path manifest_;
  std::string manifest_json_;
  std::string design_name_;
  std::string error_;
  std::vector<CadPart> parts_;
  std::vector<CadAssembly> assemblies_;
  double battery_voltage_ = 0.0;
  double battery_internal_resistance_ohm_ = 0.0;
  double bot_rotation_degrees_ = 0.0;
  DriveLayout drive_layout_ = DriveLayout::FourWheel;
  std::string two_wd_axle_ = "front";
  bool show_axis_markers_ = true;
  bool show_collision_hulls_ = false;
  char path_buffer_[1024]{};
  int selected_part_ = -1;
  int focus_part_request_ = -1;
  int focus_frames_remaining_ = 0;
  int hovered_part_ = -1;
  std::array<double, 3> hovered_hit_{};
  bool print_bed_face_picking_ = false;
  int print_bed_face_part_ = -1;
  std::vector<std::array<double, 3>> hovered_loop_;
  std::map<int, std::vector<std::vector<std::array<double, 3>>>> hole_cache_;
  bool axis_picking_ = false;
  int axis_assembly_ = 1;
  std::vector<std::array<double, 3>> axis_points_;
  std::string pick_message_;
  std::string fork_message_;
  std::mutex dialog_mutex_;
  std::string pending_path_;
  bool memory_loaded_ = false;
  uint64_t drag_calculation_generation_ = 0;
  std::future<WeaponDragCalculationResult> drag_calculation_future_;
  bool drag_calculation_running_ = false;
  int drag_calculation_status_assembly_ = -1;
  std::string drag_calculation_status_;
  bool LoadContent(const std::string& manifest_json,
                   const std::filesystem::path& root,
                   const std::map<std::string, std::vector<unsigned char>>* meshes,
                   const std::string& setup_json);
  bool GenerateImpl(std::filesystem::path* output, std::string* xml,
                    std::vector<MemoryBundleAsset>* assets,
                    FusionBundle* opponent);
};
