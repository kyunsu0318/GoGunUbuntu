#include <autoware/route_handler/route_handler.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <lanelet2_routing/RoutingGraph.h>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace std::chrono_literals;
using Id = lanelet::Id;
using Map = autoware_map_msgs::msg::LaneletMapBin;
constexpr Id a0 = 3006520, a1 = 5112272, b0 = 5039556, b1 = 5112489;

void require(bool ok, const char *reason)
{
  if (!ok) {
    throw std::runtime_error(reason);
  }
}

void check(const Map &message)
{
  require(!message.data.empty() && message.header.frame_id == "map", "Empty or wrong-frame LaneletMapBin");
  autoware::route_handler::RouteHandler handler(message);
  auto map = handler.getLaneletMapPtr();
  auto graph = handler.getRoutingGraphPtr();
  require(map && graph && handler.isMapMsgReady(), "Autoware RouteHandler did not construct the map and graph");
  require(map->regulatoryElementLayer.size() == 0, "Unexpected regulation in synthetic map");
  const auto lane = [&](Id id) { return map->laneletLayer.get(id); };
  const auto matches = [](const auto & adjacent, Id id) { return adjacent && adjacent->id() == id; };
  for (const auto & row : {std::array<Id, 3>{a0, b0, 5111389}, std::array<Id, 3>{a1, b1, 5111979}}) {
    const auto a = lane(row[0]);
    const auto b = lane(row[1]);
    require(a.rightBound().id() == row[2] && b.leftBound().id() == row[2],
      "Decoded LaneletMapBin does not share the specified linestring");
    require(a.rightBound().attributeOr("subtype", std::string()) == "dashed" &&
      a.leftBound().attributeOr("subtype", std::string()) == "solid" &&
      b.rightBound().attributeOr("subtype", std::string()) == "solid",
      "Autoware map load lost solid or dashed tags");
    require(matches(graph->right(a), row[1]) && matches(graph->left(b), row[0]),
      "Native routing graph did not recognize both directions of the shared dashed boundary");
    require(!graph->left(a) && !graph->right(b), "Native graph allows a lane change across an outer solid line");
  }
  const auto route = [&](std::vector<Id> expected, bool with_changes) {
    const auto actual = graph->shortestPath(lane(expected.front()), lane(expected.back()), 0, with_changes);
    require(static_cast<bool>(actual), "Native shortest path missing");
    std::vector<Id> ids;
    for (const auto & item : *actual) {
      ids.push_back(item.id());
    }
    require(ids == expected, "Native shortest path differs from the required leg");
  };
  // Check every outbound/return edge independently, then stitch the waypoint route.
  route({a0, b0}, true);
  route({b0, b1}, false);
  route({b1, a1}, true);
  route({a0, a1}, false);
  const auto mid_pose = [&](Id id) {
    const auto center = lane(id).centerline3d();
    require(center.size() >= 3, "Loaded centerline cannot define an interior route checkpoint");
    const auto middle = center.size() / 2;
    const auto p = center[middle];
    const auto q = center[middle + 1];
    const auto r = center[middle - 1];
    const auto yaw = std::atan2(q.y() - r.y(), q.x() - r.x());
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.z = std::sin(yaw / 2);
    pose.orientation.w = std::cos(yaw / 2);
    return pose;
  };
  lanelet::ConstLanelets pose_route;
  require(handler.planPathLaneletsBetweenCheckpoints(mid_pose(a0), mid_pose(a1), &pose_route),
    "Autoware RouteHandler could not plan between source-lane interior poses");
  require(pose_route.size() == 2 && pose_route.front().id() == a0 && pose_route.back().id() == a1,
    "Autoware pose-based route did not use the two source fixture sections");
  require(!graph->shortestPath(lane(a1), lane(a0)) &&
    !graph->shortestPath(lane(b1), lane(a0)), "Reverse-time route was accepted");
  require(!graph->shortestPath(lane(a0), lane(b0), 0, false), "A lane-change route was returned with changes disabled");
  for (const auto id : {a0, b0}) {
    require(graph->previous(lane(id), false).empty(), "External predecessor enters the isolated fixture");
  }
  for (const auto id : {a1, b1}) {
    require(graph->following(lane(id), false).empty(), "External successor leaves the isolated fixture");
  }
  require(map->laneletLayer.size() == 6, "Incorrect synthetic lanelet count");
  const auto shoulder = lane(5300001);
  require(shoulder.attributeOr("subtype", std::string()) == "road_shoulder" &&
    shoulder.rightBound().id() == lane(a0).leftBound().id(),
    "Synthetic shoulder is missing or physically disconnected");

  lanelet::ConstLanelets to_neighbor;
  auto start = mid_pose(a0);
  start.position.x = 15.0;
  auto goal = mid_pose(b1);
  goal.position.x = 198.0;
  require(handler.planPathLaneletsBetweenCheckpoints(start, goal, &to_neighbor) && !to_neighbor.empty() &&
    to_neighbor.front().id() == a0 && to_neighbor.back().id() == b1,
    "Native pose route could not connect source and target lane");
  handler.setRouteLanelets(to_neighbor);
  const auto segments = handler.createMapSegments(to_neighbor);
  require(!segments.empty() && segments.back().preferred_primitive.id == b1,
    "Native lane-change route does not end on the neighbor");
  std::ofstream serialized("normal_route_segments.json");
  require(static_cast<bool>(serialized), "Cannot write native normal route segments");
  serialized << "[";
  for (size_t i = 0; i < segments.size(); ++i) {
    if (i) serialized << ",";
    const auto & segment = segments[i];
    serialized << "{\"preferred\":" << segment.preferred_primitive.id << ",\"primitives\":[";
    for (size_t j = 0; j < segment.primitives.size(); ++j) {
      if (j) serialized << ",";
      serialized << segment.primitives[j].id;
    }
    serialized << "]}";
  }
  serialized << "]\n";
  std::ofstream out("route_report.json");
  require(static_cast<bool>(out), "Cannot write route report");
  out << "{\"pass\":true,\"loaded_lanelets\":" << map->laneletLayer.size()
      << ",\"synthetic\":true,\"regulatory_elements\":0,\"shared_ways\":[5111389,5111979],"
      << "\"outbound_follow_return\":[3006520,5039556,5112489,5112272],"
      << "\"source_follow\":[3006520,5112272],\"pose_route_pass\":true,\"reverse_blocked\":true,"
      << "\"solid_crossing_blocked\":true,\"external_connections_blocked\":true}\n";
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int code = 1;
  try {
    auto node = rclcpp::Node::make_shared("route_check", "/int92r");
    Map::ConstSharedPtr map;
    const auto sub = node->create_subscription<Map>(
      "/int92r/map/vector_map", rclcpp::QoS(1).transient_local(),
      [&](Map::ConstSharedPtr msg) { map = msg; });
    auto until = std::chrono::steady_clock::now() + 40s;
    while (rclcpp::ok() && !map && std::chrono::steady_clock::now() < until) {
      rclcpp::spin_some(node);
      for (const auto & entry : node->get_node_names()) {
        require(entry == "/int92r/route_check" || entry == "/int92r/map_projection_loader" ||
          entry == "/int92r/lanelet2_map_loader", "Unexpected node on isolated DDS domain");
      }
      rclcpp::sleep_for(100ms);
    }
    require(static_cast<bool>(map), "Timed out waiting for Autoware LaneletMapBin");
    check(*map);
    code = 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
  }
  rclcpp::shutdown();
  return code;
}
