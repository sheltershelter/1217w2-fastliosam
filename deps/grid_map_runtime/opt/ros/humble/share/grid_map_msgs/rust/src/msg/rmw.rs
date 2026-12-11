#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__msg__GridMapInfo() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__msg__GridMapInfo__init(msg: *mut GridMapInfo) -> bool;
    fn grid_map_msgs__msg__GridMapInfo__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GridMapInfo>, size: usize) -> bool;
    fn grid_map_msgs__msg__GridMapInfo__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GridMapInfo>);
    fn grid_map_msgs__msg__GridMapInfo__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GridMapInfo>, out_seq: *mut rosidl_runtime_rs::Sequence<GridMapInfo>) -> bool;
}

// Corresponds to grid_map_msgs__msg__GridMapInfo
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Resolution of the grid.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GridMapInfo {

    // This member is not documented.
    #[allow(missing_docs)]
    pub resolution: f64,

    /// Length in x-direction.
    pub length_x: f64,

    /// Length in y-direction.
    pub length_y: f64,

    /// Pose of the grid map center in the frame defined in `header`.
    pub pose: geometry_msgs::msg::rmw::Pose,

}



impl Default for GridMapInfo {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__msg__GridMapInfo__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__msg__GridMapInfo__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GridMapInfo {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMapInfo__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMapInfo__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMapInfo__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GridMapInfo {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GridMapInfo where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/msg/GridMapInfo";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__msg__GridMapInfo() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__msg__GridMap() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__msg__GridMap__init(msg: *mut GridMap) -> bool;
    fn grid_map_msgs__msg__GridMap__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GridMap>, size: usize) -> bool;
    fn grid_map_msgs__msg__GridMap__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GridMap>);
    fn grid_map_msgs__msg__GridMap__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GridMap>, out_seq: *mut rosidl_runtime_rs::Sequence<GridMap>) -> bool;
}

// Corresponds to grid_map_msgs__msg__GridMap
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Header (time and frame)

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GridMap {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// Grid map header
    pub info: super::super::msg::rmw::GridMapInfo,

    /// Grid map layer names.
    pub layers: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

    /// Grid map basic layer names (optional). The basic layers
    /// determine which layers from `layers` need to be valid
    /// in order for a cell of the grid map to be valid.
    pub basic_layers: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

    /// Grid map data.
    pub data: rosidl_runtime_rs::Sequence<std_msgs::msg::rmw::Float32MultiArray>,

    /// Row start index (default 0).
    pub outer_start_index: u16,

    /// Column start index (default 0).
    pub inner_start_index: u16,

}



impl Default for GridMap {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__msg__GridMap__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__msg__GridMap__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GridMap {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMap__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMap__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__msg__GridMap__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GridMap {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GridMap where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/msg/GridMap";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__msg__GridMap() }
  }
}


