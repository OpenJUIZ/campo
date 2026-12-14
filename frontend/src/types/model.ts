import type { Quat, Vec3 } from './pose';

export interface InitialPose {
  position: Vec3;
  rotation: Quat;
}

export interface ModelMetadata {
  id: string;
  name: string;
  created_at: string;
  description?: string;
  thumbnail?: string;
  initial_pose?: InitialPose;
}

export interface OriginInfo {
  xyz: Vec3;
  rpy: Vec3;
}

export interface MaterialInfo {
  name: string;
  rgba?: [number, number, number, number];
  texture?: string;
  texture_url?: string;
}

export type GeometryInfo =
  | {
      type: 'box';
      size: Vec3;
    }
  | {
      type: 'cylinder';
      radius: number;
      length: number;
    }
  | {
      type: 'capsule';
      radius: number;
      length: number;
    }
  | {
      type: 'sphere';
      radius: number;
    }
  | {
      type: 'mesh';
      filename: string;
      url: string;
      scale?: Vec3;
    };

export interface VisualInfo {
  name?: string;
  origin: OriginInfo;
  geometry: GeometryInfo;
  material?: MaterialInfo;
}

export interface CollisionInfo {
  name?: string;
  origin: OriginInfo;
  geometry: GeometryInfo;
}

export interface InertiaInfo {
  ixx: number;
  ixy: number;
  ixz: number;
  iyy: number;
  iyz: number;
  izz: number;
}

export interface InertialInfo {
  origin: OriginInfo;
  mass: number;
  inertia: InertiaInfo;
}

export interface LinkInfo {
  name: string;
  visuals: VisualInfo[];
  collisions: CollisionInfo[];
  inertial?: InertialInfo;
}

export type JointTypeInfo =
  | 'revolute'
  | 'continuous'
  | 'prismatic'
  | 'fixed'
  | 'floating'
  | 'planar'
  | 'spherical';

export interface JointLimitInfo {
  lower: number;
  upper: number;
  effort: number;
  velocity: number;
}

export interface JointInfo {
  name: string;
  joint_type: JointTypeInfo;
  parent: string;
  child: string;
  origin: OriginInfo;
  axis: Vec3;
  limit?: JointLimitInfo;
}

export interface ModelStructure {
  name: string;
  links: LinkInfo[];
  joints: JointInfo[];
  materials?: MaterialInfo[];
}
