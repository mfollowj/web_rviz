export type ToolMode = 'interact' | 'nav_goal' | 'pose_estimate' | 'select_block';

export type ColorTransformer = 'RGB8' | 'Intensity' | 'AxisColorZ' | 'FlatColor';

export interface Pose3D {
  x: number;
  y: number;
  z: number;
  qx: number;
  qy: number;
  qz: number;
  qw: number;
}

export interface TFItem {
  parent: string;
  child: string;
  x: number;
  y: number;
  z: number;
  qx: number;
  qy: number;
  qz: number;
  qw: number;
}

export interface PointCloudPacket {
  topic: string;
  frame_id: string;
  stamp: number;
  count: number;
  stride: number;
  hasRgb?: boolean;
  data: Float32Array; // [x, y, z, intensity_or_packed_rgb, ...]
}

export interface MapPacket {
  topic: string;
  frame_id: string;
  width: number;
  height: number;
  resolution: number;
  origin: Pose3D;
  data: Int8Array;
}

export interface OdomPacket {
  topic: string;
  frame_id: string;
  child_frame_id: string;
  stamp: number;
  pose: Pose3D;
  twist: {
    vx: number;
    vy: number;
    vz: number;
    wx: number;
    wy: number;
    wz: number;
  };
}

export interface PathPacket {
  topic: string;
  frame_id: string;
  points: [number, number, number][];
}

export interface PosePacket {
  topic: string;
  frame_id: string;
  pose: Pose3D;
}

export interface VisionBlock4D {
  class_id?: number;
  class_name?: string;
  edge_m?: number;
  overall_pose_state?: string;
  samples?: number;
  pose_4d?: {
    x_m?: number | null;
    y_m?: number | null;
    z_m?: number | null;
    yaw_rad?: number | null;
    yaw_deg?: number | null;
  };
}

export interface VisionBlocksPacket {
  topic: string;
  frame_id: string;
  blocks: VisionBlock4D[];
}

export interface DisplayConfig {
  fixedFrame: string;
  backgroundColor: string;
  grid: {
    enabled: boolean;
    cellCount: number;
    cellSize: number;
    color: string;
  };
  tf: {
    enabled: boolean;
    axisScale: number;
  };
  map: {
    enabled: boolean;
    topic: string;
    alpha: number;
  };
  priorCloud: {
    enabled: boolean;
    topic: string;
    size: number;
    colorMode: ColorTransformer;
    flatColor: string;
    minVal: number;
    maxVal: number;
  };
  liveCloud: {
    enabled: boolean;
    topic: string;
    size: number;
    decaySec: number;
    maxPoints: number;
    colorMode: ColorTransformer;
    flatColor: string;
    minVal: number;
    maxVal: number;
  };
  odom: {
    enabled: boolean;
    topic: string;
    color: string;
    arrowLength: number;
  };
  path: {
    enabled: boolean;
    topic: string;
    color: string;
  };
  globalPlan: {
    enabled: boolean;
    topic: string;
    color: string;
  };
  localPlan: {
    enabled: boolean;
    topic: string;
    color: string;
  };
  targetPose: {
    enabled: boolean;
    topic: string;
    color: string;
  };
  footprint: {
    enabled: boolean;
    size: number;
    color: string;
  };
  visionBlocks: {
    enabled: boolean;
    topic: string;
  };
  visionImage: {
    enabled: boolean;
    topic: string;
  };
  livoRgbImage: {
    enabled: boolean;
    topic: string;
  };
  visualSubMap: {
    enabled: boolean;
    topic: string;
    size: number;
    color: string;
  };
}

export const DEFAULT_DISPLAY_CONFIG: DisplayConfig = {
  fixedFrame: 'odom',
  backgroundColor: '#303030',
  grid: {
    enabled: true,
    cellCount: 30,
    cellSize: 1.0,
    color: '#6e6e6e',
  },
  tf: {
    enabled: true,
    axisScale: 0.6,
  },
  map: {
    enabled: true,
    topic: '/map',
    alpha: 0.85,
  },
  priorCloud: {
    enabled: true,
    topic: '/Laser_map',
    size: 0.04,
    colorMode: 'AxisColorZ',
    flatColor: '#90a4ae',
    minVal: -0.5,
    maxVal: 2.5,
  },
  liveCloud: {
    enabled: true,
    topic: '/cloud_registered',
    size: 0.055,
    decaySec: 6.0,
    maxPoints: 120000,
    colorMode: 'Intensity',
    flatColor: '#ff7043',
    minVal: 0,
    maxVal: 120,
  },
  odom: {
    enabled: true,
    topic: '/aft_mapped_to_init',
    color: '#ff1900',
    arrowLength: 0.8,
  },
  path: {
    enabled: true,
    topic: '/path',
    color: '#19ff00',
  },
  globalPlan: {
    enabled: true,
    topic: '/plan',
    color: '#00e5ff',
  },
  localPlan: {
    enabled: true,
    topic: '/local_plan',
    color: '#ffea00',
  },
  targetPose: {
    enabled: true,
    topic: '/mcu_bridge/target_pose',
    color: '#ff00ff',
  },
  footprint: {
    enabled: true,
    size: 0.6,
    color: '#00e676',
  },
  visionBlocks: {
    enabled: true,
    topic: '/vision/blocks_4d',
  },
  visionImage: {
    enabled: true,
    topic: '/vision/debug_image',
  },
  livoRgbImage: {
    enabled: true,
    topic: '/rgb_img',
  },
  visualSubMap: {
    enabled: true,
    topic: '/cloud_visual_sub_map_before',
    size: 0.08,
    color: '#ffeb3b',
  },
};

export interface RobotCapabilities {
  lidar: boolean;
  odom: boolean;
  prior_map: boolean;
  grid_map: boolean;
  path: boolean;
  vision: boolean;
  debug_image: boolean;
  livo_rgb_img: boolean;
  livo_visual_submap: boolean;
  rgb_cloud: boolean;
  mcu_bridge: boolean;
  nav2: boolean;
  relocalization: boolean;
}

export const ALL_CAPABILITIES: RobotCapabilities = {
  lidar: true,
  odom: true,
  prior_map: true,
  grid_map: true,
  path: true,
  vision: true,
  debug_image: true,
  livo_rgb_img: false,
  livo_visual_submap: false,
  rgb_cloud: false,
  mcu_bridge: true,
  nav2: true,
  relocalization: true,
};

export const EMPTY_CAPABILITIES: RobotCapabilities = {
  lidar: false,
  odom: false,
  prior_map: false,
  grid_map: false,
  path: false,
  vision: false,
  debug_image: false,
  livo_rgb_img: false,
  livo_visual_submap: false,
  rgb_cloud: false,
  mcu_bridge: false,
  nav2: false,
  relocalization: false,
};

// Backwards-compatible fallback if connected to an older bridge that doesn't report capabilities
export const LEGACY_FALLBACK_CAPABILITIES: RobotCapabilities = {
  lidar: true,
  odom: true,
  prior_map: false,
  grid_map: false,
  path: true,
  vision: false,
  debug_image: false,
  livo_rgb_img: false,
  livo_visual_submap: false,
  rgb_cloud: false,
  mcu_bridge: true,
  nav2: true,
  relocalization: true,
};

export interface BridgeStats {
  connected: boolean;
  mockMode: boolean;
  rosDomainId: number | null;
  liveCloudCount: number;
  priorCloudCount: number;
  fps: number;
  odomPose: { x: number; y: number; z: number; yawDeg: number } | null;
  mcuStatus: string;
  visionBlocks: VisionBlock4D[];
  lastAck: string;
  cursorPos: { x: number; y: number } | null;
}
