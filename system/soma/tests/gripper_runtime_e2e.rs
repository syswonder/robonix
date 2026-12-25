// SPDX-License-Identifier: MulanPSL-2.0

#![cfg(target_os = "linux")]

use robonix_atlas::client::{self as atlas_client, AtlasClient};
use robonix_atlas::pb as atlas_pb;
use robonix_soma::pb::contracts::{
    robonix_system_soma_get_health_client::RobonixSystemSomaGetHealthClient,
    robonix_system_soma_get_health_server::RobonixSystemSomaGetHealthServer,
};
use robonix_soma::pb::soma::GetHealthRequest;
use robonix_soma::runtime_monitor;
use robonix_soma::service::SomaService;
use robonix_soma::store::SomaBody;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use tokio::net::TcpListener;
use tokio::time::{Duration, sleep};
use tokio_stream::wrappers::TcpListenerStream;

fn reserve_address() -> std::net::SocketAddr {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("reserve port");
    listener.local_addr().expect("reserved address")
}

async fn spawn_test_atlas() -> AtlasClient {
    use robonix_atlas::service::{AtlasRegistry, serve_atlas};

    let atlas_addr = reserve_address();
    let registry = Arc::new(AtlasRegistry::default());
    tokio::spawn(serve_atlas(Arc::clone(&registry), atlas_addr));

    let mut atlas = AtlasClient::connect_with_retry(
        format!("http://{atlas_addr}"),
        50,
        Duration::from_millis(10),
    )
    .await
    .expect("connect test Atlas");
    atlas
        .register_service("soma", "robonix/system/soma", "")
        .await
        .expect("register soma");
    atlas
        .register_primitive("jodell_gripper", "robonix/primitive/gripper", "")
        .await
        .expect("register gripper primitive");
    atlas
        .declare_capability(
            "jodell_gripper",
            "robonix/lifecycle/driver",
            atlas_pb::Transport::Grpc,
            "127.0.0.1:1",
            atlas_client::grpc_params(
                "capabilities/lifecycle/driver.v1.toml",
                "robonix.contracts.RobonixLifecycleDriver",
                "/robonix.contracts.RobonixLifecycleDriver/Driver",
            ),
        )
        .await
        .expect("declare gripper shared Driver");
    atlas
        .declare_capability(
            "jodell_gripper",
            "robonix/primitive/gripper/state",
            atlas_pb::Transport::Ros2,
            "/jodell_gripper/state",
            atlas_client::ros2_params("reliable"),
        )
        .await
        .expect("declare gripper/state");
    atlas
        .set_lifecycle_state(
            "jodell_gripper",
            atlas_pb::LifecycleState::StateInactive,
            "",
        )
        .await
        .expect("initialize gripper provider");
    atlas
        .set_lifecycle_state("jodell_gripper", atlas_pb::LifecycleState::StateActive, "")
        .await
        .expect("activate gripper provider");
    atlas
}

fn write_fake_ros2_overlay(site_dir: &Path) {
    std::fs::create_dir_all(site_dir.join("rclpy")).expect("rclpy dir");
    std::fs::create_dir_all(site_dir.join("nav_msgs")).expect("nav_msgs dir");
    std::fs::create_dir_all(site_dir.join("sensor_msgs")).expect("sensor_msgs dir");
    std::fs::create_dir_all(site_dir.join("gripper")).expect("gripper dir");

    std::fs::write(
        site_dir.join("robonix_chronos_clock.py"),
        "from time import time_ns as wall_timestamp_ns\n",
    )
    .expect("clock binding fixture");
    std::fs::write(
        site_dir.join("nav_msgs/msg.py"),
        "class Odometry:\n    pass\n",
    )
    .expect("nav_msgs/msg.py");
    std::fs::write(
        site_dir.join("sensor_msgs/msg.py"),
        "class JointState:\n    pass\n",
    )
    .expect("sensor_msgs/msg.py");
    std::fs::write(
        site_dir.join("gripper/msg.py"),
        "class GripperState:\n\
         \x20   def __init__(self):\n\
         \x20       self.opening_width_valid = True\n\
         \x20       self.opening_width_m = 0.024\n\
         \x20       self.grasp_state = 2\n\
         \x20       self.motion_state = 2\n\
         \x20       self.stamp = type('Time', (), {'sec': 0, 'nanosec': 0})()\n",
    )
    .expect("gripper/msg.py");
    std::fs::write(
        site_dir.join("rclpy/qos.py"),
        "class ReliabilityPolicy:\n\
         \x20   BEST_EFFORT = 1\n\
         class QoSProfile:\n\
         \x20   def __init__(self, depth=10):\n\
         \x20       self.depth = depth\n\
         \x20       self.reliability = 0\n",
    )
    .expect("rclpy/qos.py");
    std::fs::write(
        site_dir.join("rclpy/__init__.py"),
        "import time\n\
         class _Node:\n\
         \x20   def __init__(self):\n\
         \x20       self.subs = []\n\
         \x20   def create_subscription(self, msg_cls, topic, cb, qos):\n\
         \x20       self.subs.append((msg_cls, topic, cb))\n\
         \x20       return (msg_cls, topic)\n\
         \x20   def destroy_node(self):\n\
         \x20       pass\n\
         def init(args=None):\n\
         \x20   pass\n\
         def create_node(name):\n\
         \x20   return _Node()\n\
         def spin_once(node, timeout_sec):\n\
         \x20   for msg_cls, topic, cb in node.subs:\n\
         \x20       if topic == '/jodell_gripper/state':\n\
         \x20           uninit = msg_cls()\n\
         \x20           uninit.opening_width_valid = False\n\
         \x20           uninit.opening_width_m = float('nan')\n\
         \x20           cb(uninit)\n\
         \x20           cb(msg_cls())\n\
         \x20   time.sleep(timeout_sec)\n\
         def shutdown():\n\
         \x20   pass\n",
    )
    .expect("rclpy/__init__.py");
}

#[tokio::test]
async fn gripper_state_streams_across_atlas_reader_process_and_soma_grpc() {
    let mut atlas = spawn_test_atlas().await;

    let temp = tempfile::tempdir().expect("tempdir");
    let pkg_dir = temp.path().join("primitive-jodell");
    let overlay_prefix = pkg_dir.join("rbnx-build/codegen/ros2_idl/install/gripper");
    std::fs::create_dir_all(overlay_prefix.join("share/ament_index")).expect("ament_index");
    let site_dir = overlay_prefix.join("local/lib/python3.10/dist-packages");
    write_fake_ros2_overlay(&site_dir);

    let fixture_yaml = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("testing/fixtures/test_ci/soma.yaml");
    let body = Arc::new(SomaBody::load(&fixture_yaml).expect("load fixture body"));
    let service = Arc::new(SomaService::new(body));

    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind soma");
    let soma_addr = listener.local_addr().expect("soma addr");
    let server_svc = Arc::clone(&service);
    tokio::spawn(async move {
        tonic::transport::Server::builder()
            .add_service(RobonixSystemSomaGetHealthServer::from_arc(server_svc))
            .serve_with_incoming(TcpListenerStream::new(listener))
            .await
            .expect("serve soma");
    });

    let runtime_dir = temp.path().join("soma-runtime");
    let monitor = runtime_monitor::start(
        &mut atlas,
        "soma",
        service.runtime(),
        &runtime_dir,
        &[],
        &[pkg_dir],
    )
    .await
    .expect("start runtime monitor")
    .expect("monitor started");

    for _ in 0..50 {
        let snap = service.runtime().snapshot().await.unwrap();
        if snap.grippers.first().is_some_and(|g| {
            g.opening_width_m == robonix_soma::runtime_state::FieldReading::Valid(0.024)
        }) {
            break;
        }
        sleep(Duration::from_millis(20)).await;
    }
    service.publish_runtime_snapshot().await.unwrap();

    let mut client = RobonixSystemSomaGetHealthClient::connect(format!("http://{soma_addr}"))
        .await
        .expect("connect soma client");
    let snapshot = client
        .get_health(GetHealthRequest {})
        .await
        .expect("call get_health")
        .into_inner()
        .snapshot
        .expect("health snapshot");

    let comp = snapshot
        .components
        .iter()
        .find(|c| c.id == "body/gripper/jodell_gripper")
        .expect("gripper component in snapshot");
    assert_eq!(comp.kind, 6);
    assert_eq!(comp.health, 0);
    assert_eq!(comp.operational_state, 4);

    let actuator = snapshot
        .actuators
        .iter()
        .find(|a| a.component_id == "body/gripper/jodell_gripper")
        .expect("gripper actuator in snapshot");
    let pos = actuator.position.as_ref().expect("opening width scalar");
    assert!((pos.value - 0.024).abs() < 1e-9);
    assert_eq!(pos.unit, "m");
    assert_eq!(pos.quality, 0);

    for name in ["grasp_state", "motion_state"] {
        let metric = snapshot
            .metrics
            .iter()
            .find(|m| m.component_id == "body/gripper/jodell_gripper" && m.name == name)
            .unwrap_or_else(|| panic!("missing {name} metric"));
        let val = metric.value.as_ref().expect("metric scalar");
        assert_eq!(val.value, 2.0);
        assert_eq!(val.quality, 0);
    }

    monitor.shutdown(&mut atlas).await;
}
