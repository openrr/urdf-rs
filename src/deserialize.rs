use serde::de::Visitor;
use serde::{Deserialize, Deserializer, Serialize};

use std::collections::HashMap;
use std::ops::{Deref, DerefMut};

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Mass {
    #[serde(rename(serialize = "@value"))]
    #[serde(deserialize_with = "de_f64")]
    pub value: f64,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Inertia {
    #[serde(rename(serialize = "@ixx"))]
    #[serde(deserialize_with = "de_f64")]
    pub ixx: f64,
    #[serde(rename(serialize = "@ixy"))]
    #[serde(deserialize_with = "de_f64")]
    pub ixy: f64,
    #[serde(rename(serialize = "@ixz"))]
    #[serde(deserialize_with = "de_f64")]
    pub ixz: f64,
    #[serde(rename(serialize = "@iyy"))]
    #[serde(deserialize_with = "de_f64")]
    pub iyy: f64,
    #[serde(rename(serialize = "@iyz"))]
    #[serde(deserialize_with = "de_f64")]
    pub iyz: f64,
    #[serde(rename(serialize = "@izz"))]
    #[serde(deserialize_with = "de_f64")]
    pub izz: f64,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Inertial {
    #[serde(default)]
    pub origin: Pose,
    pub mass: Mass,
    pub inertia: Inertia,
}

#[derive(Debug, Deserialize, Clone)]
#[serde(rename_all = "snake_case")]
pub enum Geometry {
    Box {
        size: Vec3,
    },
    Cylinder {
        #[serde(deserialize_with = "de_f64")]
        radius: f64,
        #[serde(deserialize_with = "de_f64")]
        length: f64,
    },
    Capsule {
        #[serde(deserialize_with = "de_f64")]
        radius: f64,
        #[serde(deserialize_with = "de_f64")]
        length: f64,
    },
    Sphere {
        #[serde(deserialize_with = "de_f64")]
        radius: f64,
    },
    Mesh {
        filename: String,
        scale: Option<Vec3>,
    },
}

impl Default for Geometry {
    fn default() -> Self {
        Self::Box {
            size: Vec3::default(),
        }
    }
}

impl Serialize for Geometry {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        // Workaround for https://github.com/openrr/urdf-rs/pull/107#discussion_r1741875356.
        #[derive(Serialize)]
        #[serde(rename_all = "snake_case")]
        enum GeometryRepr<'a> {
            Box {
                #[serde(rename(serialize = "@size"))]
                size: Vec3,
            },
            Cylinder {
                #[serde(rename(serialize = "@radius"))]
                radius: f64,
                #[serde(rename(serialize = "@length"))]
                length: f64,
            },
            Capsule {
                #[serde(rename(serialize = "@radius"))]
                radius: f64,
                #[serde(rename(serialize = "@length"))]
                length: f64,
            },
            Sphere {
                #[serde(rename(serialize = "@radius"))]
                radius: f64,
            },
            Mesh {
                #[serde(rename(serialize = "@filename"))]
                filename: &'a str,
                #[serde(rename(serialize = "@scale"), skip_serializing_if = "Option::is_none")]
                scale: Option<Vec3>,
            },
        }
        #[derive(Serialize)]
        struct GeometryTag<'a> {
            #[serde(rename(serialize = "$value"))]
            value: GeometryRepr<'a>,
        }
        let value = match *self {
            Self::Box { size } => GeometryRepr::Box { size },
            Self::Cylinder { radius, length } => GeometryRepr::Cylinder { radius, length },
            Self::Capsule { radius, length } => GeometryRepr::Capsule { radius, length },
            Self::Sphere { radius } => GeometryRepr::Sphere { radius },
            Self::Mesh {
                ref filename,
                scale,
            } => GeometryRepr::Mesh { filename, scale },
        };
        GeometryTag::serialize(&GeometryTag { value }, serializer)
    }
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Color {
    #[serde(rename(serialize = "@rgba"))]
    pub rgba: Vec4,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Texture {
    #[serde(rename(serialize = "@filename"))]
    pub filename: String,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Material {
    #[serde(rename(serialize = "@name"))]
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub color: Option<Color>,
    #[serde(
        rename(serialize = "@texture"),
        skip_serializing_if = "Option::is_none"
    )]
    pub texture: Option<Texture>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Visual {
    #[serde(rename(serialize = "@name"), skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(default)]
    pub origin: Pose,
    pub geometry: Geometry,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<Material>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Collision {
    #[serde(rename(serialize = "@name"), skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(default)]
    pub origin: Pose,
    pub geometry: Geometry,
}

/// Urdf Link element
/// See <http://wiki.ros.org/urdf/XML/link> for more detail.
#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct Link {
    #[serde(rename(serialize = "@name"))]
    pub name: String,
    #[serde(default)]
    pub inertial: Inertial,
    #[serde(default)]
    pub visual: Vec<Visual>,
    #[serde(default)]
    pub collision: Vec<Collision>,
}

#[derive(Debug, Serialize, Default, Clone, Copy, PartialEq)]
pub struct Vec3(#[serde(rename(serialize = "$text"))] pub [f64; 3]);

impl Deref for Vec3 {
    type Target = [f64; 3];

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for Vec3 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl<'de> Deserialize<'de> for Vec3 {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        deserializer.deserialize_str(Vec3Visitor)
    }
}

struct Vec3Visitor;
impl Visitor<'_> for Vec3Visitor {
    type Value = Vec3;

    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a string containing three floating point values separated by spaces")
    }

    fn visit_str<E>(self, v: &str) -> Result<Self::Value, E>
    where
        E: serde::de::Error,
    {
        let split_results: Vec<_> = v
            .split_whitespace()
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        if split_results.len() != 3 {
            return Err(E::custom(format!(
                "Wrong vector element count, expected 3 found {} for [{}]",
                split_results.len(),
                v
            )));
        }
        let mut res = [0.0f64; 3];
        res.copy_from_slice(&split_results);
        Ok(Vec3(res))
    }
}

#[derive(Debug, Serialize, Default, Clone, Copy, PartialEq)]
pub struct Vec4(#[serde(rename(serialize = "$text"))] pub [f64; 4]);

impl Deref for Vec4 {
    type Target = [f64; 4];

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for Vec4 {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl<'de> Deserialize<'de> for Vec4 {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        deserializer.deserialize_str(Vec4Visitor)
    }
}

struct Vec4Visitor;
impl Visitor<'_> for Vec4Visitor {
    type Value = Vec4;

    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a string containing four floating point values separated by spaces")
    }

    fn visit_str<E>(self, v: &str) -> Result<Self::Value, E>
    where
        E: serde::de::Error,
    {
        let split_results: Vec<_> = v
            .split_whitespace()
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        if split_results.len() != 4 {
            return Err(E::custom(format!(
                "Wrong vector element count, expected 4 found {} for [{}]",
                split_results.len(),
                v
            )));
        }
        let mut res = [0.0f64; 4];
        res.copy_from_slice(&split_results);
        Ok(Vec4(res))
    }
}

#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct Axis {
    #[serde(rename(serialize = "@xyz"))]
    pub xyz: Vec3,
}

impl Default for Axis {
    fn default() -> Axis {
        Axis {
            xyz: Vec3([1.0, 0.0, 0.0]),
        }
    }
}

#[derive(Debug, Default, Deserialize, Serialize, Clone)]
pub struct Pose {
    #[serde(rename(serialize = "@xyz"), default)]
    pub xyz: Vec3,
    #[serde(rename(serialize = "@rpy"), default)]
    pub rpy: Vec3,
}

#[derive(Debug, Default, Deserialize, Serialize, Clone)]
pub struct LinkName {
    #[serde(rename(serialize = "@link"))]
    pub link: String,
}

#[derive(Debug, Default, Deserialize, Serialize, Clone, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum JointType {
    Revolute,
    Continuous,
    Prismatic,
    #[default]
    Fixed,
    Floating,
    Planar,
    Spherical,
}

/// Joint limits.
///
/// For URDF 1.2 or later, omitted limits mean no limit and are represented as
/// infinity (`lower` is negative infinity). `acceleration`, `deceleration` and
/// `jerk` were introduced in URDF 1.2 and are infinity for older versions.
#[derive(Debug, Deserialize, Clone, PartialEq)]
pub struct JointLimit {
    #[serde(default)]
    #[serde(deserialize_with = "de_f64")]
    pub lower: f64,
    #[serde(default)]
    #[serde(deserialize_with = "de_f64")]
    pub upper: f64,
    #[serde(default)]
    #[serde(deserialize_with = "de_f64")]
    pub effort: f64,
    /// Defaults to 0 if omitted (infinity for URDF 1.2 or later), like `effort`.
    ///
    /// Unlike urdfdom, which rejects a `<limit>` without `velocity` before
    /// URDF 1.2, it may be omitted for any version, since many URDFs in the
    /// wild omit it.
    ///
    /// Before URDF 1.2, an omitted `velocity` cannot be told apart from an
    /// explicit `velocity="0"`, and it is written back as `velocity="0"`.
    /// Code that divides by this value or treats it as a hard limit should
    /// handle 0 explicitly.
    #[serde(default)]
    #[serde(deserialize_with = "de_f64")]
    pub velocity: f64,
    #[serde(default = "infinity")]
    #[serde(deserialize_with = "de_f64")]
    pub acceleration: f64,
    /// Defaults to `acceleration` if omitted.
    #[serde(default = "infinity")]
    #[serde(deserialize_with = "de_f64")]
    pub deceleration: f64,
    #[serde(default = "infinity")]
    #[serde(deserialize_with = "de_f64")]
    pub jerk: f64,
}

fn infinity() -> f64 {
    f64::INFINITY
}

impl Default for JointLimit {
    fn default() -> Self {
        Self {
            lower: 0.0,
            upper: 0.0,
            effort: 0.0,
            velocity: 0.0,
            acceleration: f64::INFINITY,
            deceleration: f64::INFINITY,
            jerk: f64::INFINITY,
        }
    }
}

impl Serialize for JointLimit {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        // Infinite values mean no limit and are omitted (urdfdom cannot parse
        // "inf"). `deceleration` is omitted if it is the same as
        // `acceleration`, which is its default.
        #[derive(Serialize)]
        struct JointLimitRepr {
            #[serde(rename(serialize = "@lower"), skip_serializing_if = "Option::is_none")]
            lower: Option<f64>,
            #[serde(rename(serialize = "@upper"), skip_serializing_if = "Option::is_none")]
            upper: Option<f64>,
            #[serde(rename(serialize = "@effort"), skip_serializing_if = "Option::is_none")]
            effort: Option<f64>,
            #[serde(
                rename(serialize = "@velocity"),
                skip_serializing_if = "Option::is_none"
            )]
            velocity: Option<f64>,
            #[serde(
                rename(serialize = "@acceleration"),
                skip_serializing_if = "Option::is_none"
            )]
            acceleration: Option<f64>,
            #[serde(
                rename(serialize = "@deceleration"),
                skip_serializing_if = "Option::is_none"
            )]
            deceleration: Option<f64>,
            #[serde(rename(serialize = "@jerk"), skip_serializing_if = "Option::is_none")]
            jerk: Option<f64>,
        }
        let finite = |v: f64| v.is_finite().then_some(v);
        JointLimitRepr {
            lower: finite(self.lower),
            upper: finite(self.upper),
            effort: finite(self.effort),
            velocity: finite(self.velocity),
            acceleration: finite(self.acceleration),
            deceleration: (self.deceleration != self.acceleration).then_some(self.deceleration),
            jerk: finite(self.jerk),
        }
        .serialize(serializer)
    }
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Mimic {
    #[serde(rename(serialize = "@joint"))]
    pub joint: String,
    // `default` is needed when using `deserialize_with`: https://github.com/serde-rs/serde/issues/723#issuecomment-368135287
    #[serde(
        rename(serialize = "@multiplier"),
        default,
        skip_serializing_if = "Option::is_none"
    )]
    #[serde(deserialize_with = "de_opt_f64")]
    pub multiplier: Option<f64>,
    // `default` is needed when using `deserialize_with`: https://github.com/serde-rs/serde/issues/723#issuecomment-368135287
    #[serde(
        rename(serialize = "@offset"),
        default,
        skip_serializing_if = "Option::is_none"
    )]
    #[serde(deserialize_with = "de_opt_f64")]
    pub offset: Option<f64>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct SafetyController {
    #[serde(rename(serialize = "@soft_lower_limit"), default)]
    #[serde(deserialize_with = "de_f64")]
    pub soft_lower_limit: f64,
    #[serde(rename(serialize = "@soft_upper_limit"), default)]
    #[serde(deserialize_with = "de_f64")]
    pub soft_upper_limit: f64,
    #[serde(rename(serialize = "@k_position"), default)]
    #[serde(deserialize_with = "de_f64")]
    pub k_position: f64,
    #[serde(rename(serialize = "@k_velocity"))]
    #[serde(deserialize_with = "de_f64")]
    pub k_velocity: f64,
}

/// Urdf Joint element
/// See <http://wiki.ros.org/urdf/XML/joint> for more detail.
#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct Joint {
    #[serde(rename(serialize = "@name"))]
    pub name: String,
    #[serde(rename(deserialize = "type", serialize = "@type"))]
    pub joint_type: JointType,
    #[serde(default)]
    pub origin: Pose,
    pub parent: LinkName,
    pub child: LinkName,
    #[serde(default)]
    pub axis: Axis,
    #[serde(default)]
    pub limit: JointLimit,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub calibration: Option<Calibration>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dynamics: Option<Dynamics>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mimic: Option<Mimic>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub safety_controller: Option<SafetyController>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Calibration {
    // `default` is needed when using `deserialize_with`: https://github.com/serde-rs/serde/issues/723#issuecomment-368135287
    #[serde(
        rename(serialize = "@rising"),
        default,
        skip_serializing_if = "Option::is_none"
    )]
    #[serde(deserialize_with = "de_opt_f64")]
    pub rising: Option<f64>,
    // `default` is needed when using `deserialize_with`: https://github.com/serde-rs/serde/issues/723#issuecomment-368135287
    #[serde(
        rename(serialize = "@falling"),
        default,
        skip_serializing_if = "Option::is_none"
    )]
    #[serde(deserialize_with = "de_opt_f64")]
    pub falling: Option<f64>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
pub struct Dynamics {
    #[serde(rename(serialize = "@damping"), default)]
    #[serde(deserialize_with = "de_f64")]
    pub damping: f64,
    #[serde(rename(serialize = "@friction"), default)]
    #[serde(deserialize_with = "de_f64")]
    pub friction: f64,
}

/// Top level struct to access urdf.
///
/// # Compatibility Note
///
/// This type and its descendant types implement `serde::Serialize` and
/// `serde::Deserialize`. However, because XML serialization and deserialization
/// using `serde` require embedding special markers to distinguish between
/// attributes and elements, there is no stability guarantee as to exactly which
/// `serde` representation these types will be serialized with.
///
/// In other words, serialization and deserialization without going through
/// functions provided by this crate such as [`read_from_string`](crate::read_from_string)
/// or [`write_to_string`](crate::write_to_string) may not work as expected at all
/// or in the future.
///
/// This is intentional to remove the need to create semver-incompatible
/// release of this crate every time an XML-related crate, which frequently
/// creates semver-incompatible releases is updated. And it also allows
/// improving our situation of depending on multiple XML-related crates without
/// a change considered breaking.
#[derive(Debug, Deserialize, Serialize, Clone)]
#[serde(rename = "robot")]
pub struct Robot {
    #[serde(rename(serialize = "@name"), default)]
    pub name: String,

    /// The URDF version, such as `"1.1"`. `None` means version 1.0.
    #[serde(
        rename(serialize = "@version"),
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub version: Option<String>,

    #[serde(rename = "link", default, skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<Link>,

    #[serde(rename = "joint", default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<Joint>,

    #[serde(rename = "material", default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<Material>,
}

impl Robot {
    /// Convert Robot into RobotTree
    /// RobotTree is a tree structure of Robot, which makes it easier to traverse the robot structure.
    /// you can use `Robot::into_tree` to convert Robot into RobotTree.
    /// you can also see the tree structure by using `RobotTree::format_tree` method.
    pub fn into_tree(self) -> RobotTree {
        assert!(
            !self.links.is_empty(),
            "Robot::into_tree requires at least one link",
        );

        let mut links_iter = self.links.into_iter();
        let root_link = links_iter
            .next()
            .expect("checked above for at least one link");
        let mut link_map: HashMap<String, Link> =
            links_iter.map(|link| (link.name.clone(), link)).collect();

        let mut adjacency: HashMap<String, Vec<Joint>> = HashMap::new();
        for joint in self.joints {
            adjacency
                .entry(joint.parent.link.clone())
                .or_default()
                .push(joint);
        }

        let tree = build_robot_tree(root_link, &mut link_map, &mut adjacency);

        if let Some(orphan) = link_map.keys().next() {
            panic!(
                "Unreachable link `{}` found while building RobotTree",
                orphan
            );
        }
        if let Some(orphan_parent) = adjacency.keys().next() {
            panic!(
                "Parent link `{}` has outgoing joints but is missing from the tree",
                orphan_parent
            );
        }

        tree
    }
}

#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct RobotTree {
    pub link: Link,
    pub joint: Vec<Joint>,
    pub children: Vec<RobotTree>,
}

impl std::fmt::Display for RobotTree {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        fn walk(node: &RobotTree, prefix: String, out: &mut String) {
            assert_eq!(node.joint.len(), node.children.len());
            let child_count = node.children.len();
            for (index, (joint, child)) in node.joint.iter().zip(node.children.iter()).enumerate() {
                out.push_str(&prefix);
                out.push_str("+-- ");
                out.push_str(&child.link.name);
                out.push_str(" [joint: ");
                out.push_str(&joint.name);
                out.push_str("]\n");

                let mut child_prefix = prefix.clone();
                child_prefix.push_str(if index + 1 == child_count {
                    "    "
                } else {
                    "|   "
                });
                walk(child, child_prefix, out);
            }
        }

        let mut out = String::new();
        out.push_str(&self.link.name);
        out.push('\n');
        walk(self, String::new(), &mut out);
        write!(f, "{}", out)
    }
}

fn build_robot_tree(
    link: Link,
    links: &mut HashMap<String, Link>,
    adjacency: &mut HashMap<String, Vec<Joint>>,
) -> RobotTree {
    let joints = adjacency.remove(&link.name).unwrap_or_default();
    let mut edges = Vec::with_capacity(joints.len());
    let mut children = Vec::with_capacity(joints.len());

    for joint in joints {
        let child_name = joint.child.link.clone();
        let child_link = links.remove(&child_name).unwrap_or_else(|| {
            panic!(
                "Joint `{}` references missing child link `{}`",
                joint.name, child_name
            )
        });
        let child_tree = build_robot_tree(child_link, links, adjacency);
        edges.push(joint);
        children.push(child_tree);
    }

    RobotTree {
        link,
        joint: edges,
        children,
    }
}

fn de_f64<'de, D>(deserializer: D) -> Result<f64, D::Error>
where
    D: Deserializer<'de>,
{
    deserializer.deserialize_str(F64Visitor)
}
fn de_opt_f64<'de, D>(deserializer: D) -> Result<Option<f64>, D::Error>
where
    D: Deserializer<'de>,
{
    deserializer.deserialize_option(OptF64Visitor)
}

struct F64Visitor;
impl Visitor<'_> for F64Visitor {
    type Value = f64;

    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a string containing one floating point value")
    }

    fn visit_str<E>(self, v: &str) -> Result<Self::Value, E>
    where
        E: serde::de::Error,
    {
        let res = v.trim().parse::<f64>().map_err(E::custom)?;
        Ok(res)
    }
}
struct OptF64Visitor;
impl<'de> Visitor<'de> for OptF64Visitor {
    type Value = Option<f64>;

    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a string containing one floating point value")
    }

    fn visit_some<D>(self, deserializer: D) -> Result<Self::Value, D::Error>
    where
        D: Deserializer<'de>,
    {
        deserializer.deserialize_str(F64Visitor).map(Some)
    }

    fn visit_none<E>(self) -> Result<Self::Value, E>
    where
        E: serde::de::Error,
    {
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use crate::read_file;
    use std::path::PathBuf;

    #[test]
    fn renders_sample_tree() {
        let mut sample = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        sample.push("sample.urdf");

        let robot = read_file(sample).expect("sample urdf should load");
        let tree = robot.into_tree();
        let rendered = format!("{tree}");

        let expected = "\
root
+-- shoulder1 [joint: shoulder_yaw]
    +-- shoulder2 [joint: shoulder_pitch]
        +-- shoulder3 [joint: shoulder_roll]
            +-- elbow1 [joint: elbow_pitch]
                +-- wrist1 [joint: wrist_yaw]
                    +-- wrist2 [joint: wrist_pitch]
";

        assert_eq!(rendered, expected);
    }
}
