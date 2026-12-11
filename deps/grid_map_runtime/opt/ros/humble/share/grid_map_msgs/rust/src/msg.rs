#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to grid_map_msgs__msg__GridMapInfo
/// Resolution of the grid.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub pose: geometry_msgs::msg::Pose,

}



impl Default for GridMapInfo {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::GridMapInfo::default())
  }
}

impl rosidl_runtime_rs::Message for GridMapInfo {
  type RmwMsg = super::msg::rmw::GridMapInfo;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        resolution: msg.resolution,
        length_x: msg.length_x,
        length_y: msg.length_y,
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(msg.pose)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      resolution: msg.resolution,
      length_x: msg.length_x,
      length_y: msg.length_y,
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(&msg.pose)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      resolution: msg.resolution,
      length_x: msg.length_x,
      length_y: msg.length_y,
      pose: geometry_msgs::msg::Pose::from_rmw_message(msg.pose),
    }
  }
}


// Corresponds to grid_map_msgs__msg__GridMap
/// Header (time and frame)

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GridMap {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// Grid map header
    pub info: super::msg::GridMapInfo,

    /// Grid map layer names.
    pub layers: Vec<std::string::String>,

    /// Grid map basic layer names (optional). The basic layers
    /// determine which layers from `layers` need to be valid
    /// in order for a cell of the grid map to be valid.
    pub basic_layers: Vec<std::string::String>,

    /// Grid map data.
    pub data: Vec<std_msgs::msg::Float32MultiArray>,

    /// Row start index (default 0).
    pub outer_start_index: u16,

    /// Column start index (default 0).
    pub inner_start_index: u16,

}



impl Default for GridMap {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::GridMap::default())
  }
}

impl rosidl_runtime_rs::Message for GridMap {
  type RmwMsg = super::msg::rmw::GridMap;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        info: super::msg::GridMapInfo::into_rmw_message(std::borrow::Cow::Owned(msg.info)).into_owned(),
        layers: msg.layers
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        basic_layers: msg.basic_layers
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        data: msg.data
          .into_iter()
          .map(|elem| std_msgs::msg::Float32MultiArray::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
        outer_start_index: msg.outer_start_index,
        inner_start_index: msg.inner_start_index,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        info: super::msg::GridMapInfo::into_rmw_message(std::borrow::Cow::Borrowed(&msg.info)).into_owned(),
        layers: msg.layers
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        basic_layers: msg.basic_layers
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        data: msg.data
          .iter()
          .map(|elem| std_msgs::msg::Float32MultiArray::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      outer_start_index: msg.outer_start_index,
      inner_start_index: msg.inner_start_index,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      info: super::msg::GridMapInfo::from_rmw_message(msg.info),
      layers: msg.layers
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      basic_layers: msg.basic_layers
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      data: msg.data
          .into_iter()
          .map(std_msgs::msg::Float32MultiArray::from_rmw_message)
          .collect(),
      outer_start_index: msg.outer_start_index,
      inner_start_index: msg.inner_start_index,
    }
  }
}


