#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to grid_map_msgs__srv__SetGridMap_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetGridMap_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub map: super::msg::GridMap,

}



impl Default for SetGridMap_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetGridMap_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetGridMap_Request {
  type RmwMsg = super::srv::rmw::SetGridMap_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        map: super::msg::GridMap::into_rmw_message(std::borrow::Cow::Owned(msg.map)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        map: super::msg::GridMap::into_rmw_message(std::borrow::Cow::Borrowed(&msg.map)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      map: super::msg::GridMap::from_rmw_message(msg.map),
    }
  }
}


// Corresponds to grid_map_msgs__srv__SetGridMap_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetGridMap_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetGridMap_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetGridMap_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetGridMap_Response {
  type RmwMsg = super::srv::rmw::SetGridMap_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to grid_map_msgs__srv__GetGridMap_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMap_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub frame_id: std::string::String,

    /// Requested submap position in x-direction.
    pub position_x: f64,

    /// Requested submap position in y-direction.
    pub position_y: f64,

    /// Requested submap length in x-direction.
    pub length_x: f64,

    /// Requested submap width in y-direction.
    pub length_y: f64,

    /// Requested layers. If empty, get all layers.
    pub layers: Vec<std::string::String>,

}



impl Default for GetGridMap_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::GetGridMap_Request::default())
  }
}

impl rosidl_runtime_rs::Message for GetGridMap_Request {
  type RmwMsg = super::srv::rmw::GetGridMap_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        frame_id: msg.frame_id.as_str().into(),
        position_x: msg.position_x,
        position_y: msg.position_y,
        length_x: msg.length_x,
        length_y: msg.length_y,
        layers: msg.layers
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        frame_id: msg.frame_id.as_str().into(),
      position_x: msg.position_x,
      position_y: msg.position_y,
      length_x: msg.length_x,
      length_y: msg.length_y,
        layers: msg.layers
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      frame_id: msg.frame_id.to_string(),
      position_x: msg.position_x,
      position_y: msg.position_y,
      length_x: msg.length_x,
      length_y: msg.length_y,
      layers: msg.layers
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
    }
  }
}


// Corresponds to grid_map_msgs__srv__GetGridMap_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMap_Response {
    /// Submap
    pub map: super::msg::GridMap,

}



impl Default for GetGridMap_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::GetGridMap_Response::default())
  }
}

impl rosidl_runtime_rs::Message for GetGridMap_Response {
  type RmwMsg = super::srv::rmw::GetGridMap_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        map: super::msg::GridMap::into_rmw_message(std::borrow::Cow::Owned(msg.map)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        map: super::msg::GridMap::into_rmw_message(std::borrow::Cow::Borrowed(&msg.map)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      map: super::msg::GridMap::from_rmw_message(msg.map),
    }
  }
}


// Corresponds to grid_map_msgs__srv__GetGridMapInfo_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMapInfo_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for GetGridMapInfo_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::GetGridMapInfo_Request::default())
  }
}

impl rosidl_runtime_rs::Message for GetGridMapInfo_Request {
  type RmwMsg = super::srv::rmw::GetGridMapInfo_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to grid_map_msgs__srv__GetGridMapInfo_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GetGridMapInfo_Response {
    /// Grid map info
    pub info: super::msg::GridMapInfo,

}



impl Default for GetGridMapInfo_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::GetGridMapInfo_Response::default())
  }
}

impl rosidl_runtime_rs::Message for GetGridMapInfo_Response {
  type RmwMsg = super::srv::rmw::GetGridMapInfo_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        info: super::msg::GridMapInfo::into_rmw_message(std::borrow::Cow::Owned(msg.info)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        info: super::msg::GridMapInfo::into_rmw_message(std::borrow::Cow::Borrowed(&msg.info)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      info: super::msg::GridMapInfo::from_rmw_message(msg.info),
    }
  }
}


// Corresponds to grid_map_msgs__srv__ProcessFile_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ProcessFile_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub file_path: std::string::String,

    /// For ROS bags: topic name that should be processed (optional).
    pub topic_name: std::string::String,

}



impl Default for ProcessFile_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ProcessFile_Request::default())
  }
}

impl rosidl_runtime_rs::Message for ProcessFile_Request {
  type RmwMsg = super::srv::rmw::ProcessFile_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        file_path: msg.file_path.as_str().into(),
        topic_name: msg.topic_name.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        file_path: msg.file_path.as_str().into(),
        topic_name: msg.topic_name.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      file_path: msg.file_path.to_string(),
      topic_name: msg.topic_name.to_string(),
    }
  }
}


// Corresponds to grid_map_msgs__srv__ProcessFile_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ProcessFile_Response {
    /// True if file processing was successful.
    pub success: bool,

}



impl Default for ProcessFile_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ProcessFile_Response::default())
  }
}

impl rosidl_runtime_rs::Message for ProcessFile_Response {
  type RmwMsg = super::srv::rmw::ProcessFile_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        success: msg.success,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      success: msg.success,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      success: msg.success,
    }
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


