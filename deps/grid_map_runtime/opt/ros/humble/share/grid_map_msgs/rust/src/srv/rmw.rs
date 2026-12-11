#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__SetGridMap_Request() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__SetGridMap_Request__init(msg: *mut SetGridMap_Request) -> bool;
    fn grid_map_msgs__srv__SetGridMap_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Request>, size: usize) -> bool;
    fn grid_map_msgs__srv__SetGridMap_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Request>);
    fn grid_map_msgs__srv__SetGridMap_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetGridMap_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Request>) -> bool;
}

// Corresponds to grid_map_msgs__srv__SetGridMap_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetGridMap_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub map: super::super::msg::rmw::GridMap,

}



impl Default for SetGridMap_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__SetGridMap_Request__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__SetGridMap_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetGridMap_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetGridMap_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetGridMap_Request where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/SetGridMap_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__SetGridMap_Request() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__SetGridMap_Response() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__SetGridMap_Response__init(msg: *mut SetGridMap_Response) -> bool;
    fn grid_map_msgs__srv__SetGridMap_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Response>, size: usize) -> bool;
    fn grid_map_msgs__srv__SetGridMap_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Response>);
    fn grid_map_msgs__srv__SetGridMap_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetGridMap_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetGridMap_Response>) -> bool;
}

// Corresponds to grid_map_msgs__srv__SetGridMap_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetGridMap_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetGridMap_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__SetGridMap_Response__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__SetGridMap_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetGridMap_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__SetGridMap_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetGridMap_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetGridMap_Response where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/SetGridMap_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__SetGridMap_Response() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMap_Request() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__GetGridMap_Request__init(msg: *mut GetGridMap_Request) -> bool;
    fn grid_map_msgs__srv__GetGridMap_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Request>, size: usize) -> bool;
    fn grid_map_msgs__srv__GetGridMap_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Request>);
    fn grid_map_msgs__srv__GetGridMap_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GetGridMap_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Request>) -> bool;
}

// Corresponds to grid_map_msgs__srv__GetGridMap_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMap_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub frame_id: rosidl_runtime_rs::String,

    /// Requested submap position in x-direction.
    pub position_x: f64,

    /// Requested submap position in y-direction.
    pub position_y: f64,

    /// Requested submap length in x-direction.
    pub length_x: f64,

    /// Requested submap width in y-direction.
    pub length_y: f64,

    /// Requested layers. If empty, get all layers.
    pub layers: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

}



impl Default for GetGridMap_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__GetGridMap_Request__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__GetGridMap_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GetGridMap_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GetGridMap_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GetGridMap_Request where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/GetGridMap_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMap_Request() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMap_Response() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__GetGridMap_Response__init(msg: *mut GetGridMap_Response) -> bool;
    fn grid_map_msgs__srv__GetGridMap_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Response>, size: usize) -> bool;
    fn grid_map_msgs__srv__GetGridMap_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Response>);
    fn grid_map_msgs__srv__GetGridMap_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GetGridMap_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<GetGridMap_Response>) -> bool;
}

// Corresponds to grid_map_msgs__srv__GetGridMap_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMap_Response {
    /// Submap
    pub map: super::super::msg::rmw::GridMap,

}



impl Default for GetGridMap_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__GetGridMap_Response__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__GetGridMap_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GetGridMap_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMap_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GetGridMap_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GetGridMap_Response where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/GetGridMap_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMap_Response() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMapInfo_Request() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__GetGridMapInfo_Request__init(msg: *mut GetGridMapInfo_Request) -> bool;
    fn grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Request>, size: usize) -> bool;
    fn grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Request>);
    fn grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GetGridMapInfo_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Request>) -> bool;
}

// Corresponds to grid_map_msgs__srv__GetGridMapInfo_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMapInfo_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for GetGridMapInfo_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__GetGridMapInfo_Request__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__GetGridMapInfo_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GetGridMapInfo_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GetGridMapInfo_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GetGridMapInfo_Request where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/GetGridMapInfo_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMapInfo_Request() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMapInfo_Response() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__GetGridMapInfo_Response__init(msg: *mut GetGridMapInfo_Response) -> bool;
    fn grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Response>, size: usize) -> bool;
    fn grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Response>);
    fn grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GetGridMapInfo_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<GetGridMapInfo_Response>) -> bool;
}

// Corresponds to grid_map_msgs__srv__GetGridMapInfo_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMapInfo_Response {
    /// Grid map info
    pub info: super::super::msg::rmw::GridMapInfo,

}



impl Default for GetGridMapInfo_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__GetGridMapInfo_Response__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__GetGridMapInfo_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GetGridMapInfo_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__GetGridMapInfo_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GetGridMapInfo_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GetGridMapInfo_Response where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/GetGridMapInfo_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__GetGridMapInfo_Response() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__ProcessFile_Request() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__ProcessFile_Request__init(msg: *mut ProcessFile_Request) -> bool;
    fn grid_map_msgs__srv__ProcessFile_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Request>, size: usize) -> bool;
    fn grid_map_msgs__srv__ProcessFile_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Request>);
    fn grid_map_msgs__srv__ProcessFile_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ProcessFile_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Request>) -> bool;
}

// Corresponds to grid_map_msgs__srv__ProcessFile_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ProcessFile_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub file_path: rosidl_runtime_rs::String,

    /// For ROS bags: topic name that should be processed (optional).
    pub topic_name: rosidl_runtime_rs::String,

}



impl Default for ProcessFile_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__ProcessFile_Request__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__ProcessFile_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ProcessFile_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ProcessFile_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ProcessFile_Request where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/ProcessFile_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__ProcessFile_Request() }
  }
}


#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__ProcessFile_Response() -> *const std::ffi::c_void;
}

#[link(name = "grid_map_msgs__rosidl_generator_c")]
extern "C" {
    fn grid_map_msgs__srv__ProcessFile_Response__init(msg: *mut ProcessFile_Response) -> bool;
    fn grid_map_msgs__srv__ProcessFile_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Response>, size: usize) -> bool;
    fn grid_map_msgs__srv__ProcessFile_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Response>);
    fn grid_map_msgs__srv__ProcessFile_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ProcessFile_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<ProcessFile_Response>) -> bool;
}

// Corresponds to grid_map_msgs__srv__ProcessFile_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ProcessFile_Response {
    /// True if file processing was successful.
    pub success: bool,

}



impl Default for ProcessFile_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !grid_map_msgs__srv__ProcessFile_Response__init(&mut msg as *mut _) {
        panic!("Call to grid_map_msgs__srv__ProcessFile_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ProcessFile_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { grid_map_msgs__srv__ProcessFile_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ProcessFile_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ProcessFile_Response where Self: Sized {
  const TYPE_NAME: &'static str = "grid_map_msgs/srv/ProcessFile_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__grid_map_msgs__srv__ProcessFile_Response() }
  }
}






#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__SetGridMap() -> *const std::ffi::c_void;
}

// Corresponds to grid_map_msgs__srv__SetGridMap
#[allow(missing_docs, non_camel_case_types)]
pub struct SetGridMap;

impl rosidl_runtime_rs::Service for SetGridMap {
    type Request = SetGridMap_Request;
    type Response = SetGridMap_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__SetGridMap() }
    }
}




#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__GetGridMap() -> *const std::ffi::c_void;
}

// Corresponds to grid_map_msgs__srv__GetGridMap
#[allow(missing_docs, non_camel_case_types)]
pub struct GetGridMap;

impl rosidl_runtime_rs::Service for GetGridMap {
    type Request = GetGridMap_Request;
    type Response = GetGridMap_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__GetGridMap() }
    }
}




#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__GetGridMapInfo() -> *const std::ffi::c_void;
}

// Corresponds to grid_map_msgs__srv__GetGridMapInfo
#[allow(missing_docs, non_camel_case_types)]
pub struct GetGridMapInfo;

impl rosidl_runtime_rs::Service for GetGridMapInfo {
    type Request = GetGridMapInfo_Request;
    type Response = GetGridMapInfo_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__GetGridMapInfo() }
    }
}




#[link(name = "grid_map_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__ProcessFile() -> *const std::ffi::c_void;
}

// Corresponds to grid_map_msgs__srv__ProcessFile
#[allow(missing_docs, non_camel_case_types)]
pub struct ProcessFile;

impl rosidl_runtime_rs::Service for ProcessFile {
    type Request = ProcessFile_Request;
    type Response = ProcessFile_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__grid_map_msgs__srv__ProcessFile() }
    }
}


