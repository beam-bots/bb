# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.CollisionTest do
  use ExUnit.Case, async: true

  alias BB.Collision
  alias BB.Error.Invalid.CollisionMesh
  alias BB.ExampleRobots.{CollisionMeshRobot, CollisionTestArm, MissingCollisionMeshRobot}
  alias BB.Math.{Quaternion, Vec3}

  describe "build_adjacency_set/1" do
    test "builds adjacency set from robot topology" do
      robot = CollisionTestArm.robot()
      adjacent = Collision.build_adjacency_set(robot)

      # Base and upper_arm are connected via shoulder joint
      assert MapSet.member?(adjacent, {:base, :upper_arm})
      assert MapSet.member?(adjacent, {:upper_arm, :base})

      # Upper_arm and forearm are connected via elbow joint
      assert MapSet.member?(adjacent, {:upper_arm, :forearm})
      assert MapSet.member?(adjacent, {:forearm, :upper_arm})

      # Base and forearm are NOT adjacent
      refute MapSet.member?(adjacent, {:base, :forearm})
      refute MapSet.member?(adjacent, {:forearm, :base})
    end
  end

  describe "self_collision?/3" do
    test "returns false when robot is in safe configuration" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      refute Collision.self_collision?(robot, positions)
    end

    test "returns true when robot is in self-collision with margin" do
      robot = CollisionTestArm.robot()
      # With a very large margin, the collision volumes expand enough to overlap
      positions = %{shoulder: 0.0, elbow: 0.0}

      # Without margin, no collision (links are well separated)
      refute Collision.self_collision?(robot, positions)

      # With very large margin (0.5m), base and forearm volumes will overlap
      assert Collision.self_collision?(robot, positions, margin: 0.5)
    end

    test "respects margin parameter" do
      robot = CollisionTestArm.robot()
      # Configuration that's close but not quite colliding
      positions = %{shoulder: 0.0, elbow: 2.5}

      # Without margin, no collision
      refute Collision.self_collision?(robot, positions)

      # With large margin, should detect near-collision
      assert Collision.self_collision?(robot, positions, margin: 0.1)
    end
  end

  describe "detect_self_collisions/3" do
    test "returns empty list when no collisions" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      assert [] = Collision.detect_self_collisions(robot, positions)
    end

    test "returns collision info when colliding" do
      robot = CollisionTestArm.robot()
      # Use large margin to force collision
      positions = %{shoulder: 0.0, elbow: 0.0}

      collisions = Collision.detect_self_collisions(robot, positions, margin: 0.5)

      assert [collision | _] = collisions
      assert is_atom(collision.link_a)
      assert is_atom(collision.link_b)
      assert is_float(collision.penetration_depth)
      assert collision.penetration_depth > 0
    end

    test "does not report collisions between adjacent links" do
      robot = CollisionTestArm.robot()
      # Even with extreme angles, adjacent links should not report collision
      positions = %{shoulder: 0.0, elbow: 0.5}

      collisions = Collision.detect_self_collisions(robot, positions)

      for collision <- collisions do
        # No collision should be between adjacent pairs
        refute {collision.link_a, collision.link_b} in [
                 {:base, :upper_arm},
                 {:upper_arm, :base},
                 {:upper_arm, :forearm},
                 {:forearm, :upper_arm}
               ]
      end
    end
  end

  describe "obstacle/3 and obstacle/4" do
    test "creates sphere obstacle" do
      centre = Vec3.new(1.0, 2.0, 3.0)
      obstacle = Collision.obstacle(:sphere, centre, 0.5)

      assert obstacle.type == :sphere
      assert {:sphere, ^centre, 0.5} = obstacle.geometry
      assert {min_pt, max_pt} = obstacle.aabb
      assert_in_delta Vec3.x(min_pt), 0.5, 0.001
      assert_in_delta Vec3.x(max_pt), 1.5, 0.001
    end

    test "creates capsule obstacle" do
      point_a = Vec3.new(0.0, 0.0, 0.0)
      point_b = Vec3.new(1.0, 0.0, 0.0)
      obstacle = Collision.obstacle(:capsule, point_a, point_b, 0.1)

      assert obstacle.type == :capsule
      assert {:capsule, ^point_a, ^point_b, 0.1} = obstacle.geometry
    end

    test "creates axis-aligned box obstacle" do
      centre = Vec3.new(0.0, 0.0, 0.0)
      half_extents = Vec3.new(1.0, 0.5, 0.25)
      obstacle = Collision.obstacle(:box, centre, half_extents)

      assert obstacle.type == :box
      {min_pt, max_pt} = obstacle.aabb
      assert_in_delta Vec3.x(min_pt), -1.0, 0.001
      assert_in_delta Vec3.y(min_pt), -0.5, 0.001
      assert_in_delta Vec3.x(max_pt), 1.0, 0.001
      assert_in_delta Vec3.y(max_pt), 0.5, 0.001
    end

    test "creates oriented box obstacle" do
      centre = Vec3.new(0.0, 0.0, 0.0)
      half_extents = Vec3.new(1.0, 0.5, 0.25)
      rotation = Quaternion.from_axis_angle(Vec3.unit_z(), :math.pi() / 4)
      obstacle = Collision.obstacle(:box, centre, half_extents, rotation)

      assert obstacle.type == :box
      # Rotated box AABB should be larger than axis-aligned version
      {min_pt, max_pt} = obstacle.aabb
      # When rotated 45 degrees, the 1.0 and 0.5 extents project to about 1.06 in X and Y
      assert Vec3.x(min_pt) < -1.0
      assert Vec3.x(max_pt) > 1.0
    end
  end

  describe "collides_with?/4" do
    test "returns false when robot doesn't collide with obstacles" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      # Obstacle far from robot
      obstacles = [Collision.obstacle(:sphere, Vec3.new(10.0, 0.0, 0.0), 0.1)]

      refute Collision.collides_with?(robot, positions, obstacles)
    end

    test "returns true when robot collides with obstacle" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      # Obstacle at robot base position
      obstacles = [Collision.obstacle(:sphere, Vec3.new(0.0, 0.0, 0.0), 0.2)]

      assert Collision.collides_with?(robot, positions, obstacles)
    end

    test "returns false with empty obstacle list" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      refute Collision.collides_with?(robot, positions, [])
    end
  end

  describe "detect_collisions/4" do
    test "returns empty list when no collisions" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      obstacles = [Collision.obstacle(:sphere, Vec3.new(10.0, 0.0, 0.0), 0.1)]

      assert [] = Collision.detect_collisions(robot, positions, obstacles)
    end

    test "returns collision info when robot collides with obstacle" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      # Obstacle overlapping with base
      obstacles = [Collision.obstacle(:sphere, Vec3.new(0.0, 0.0, 0.0), 0.2)]

      collisions = Collision.detect_collisions(robot, positions, obstacles)

      assert [collision | _] = collisions
      assert collision.link_b == :environment
      assert is_float(collision.penetration_depth)
    end

    test "detects collision with multiple obstacles" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      obstacles = [
        Collision.obstacle(:sphere, Vec3.new(0.0, 0.0, 0.0), 0.2),
        Collision.obstacle(:sphere, Vec3.new(0.3, 0.0, 0.1), 0.1)
      ]

      collisions = Collision.detect_collisions(robot, positions, obstacles)

      # Should detect collisions with both obstacles
      assert length(collisions) >= 2
    end

    test "respects margin parameter" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      # The base is 0.05 m tall about the origin, so its underside is at z = -0.025
      # and this sphere's top, at z = -0.05, is 0.025 m below it. The margin is
      # added to both geometries, so it closes the gap twice as fast.
      obstacles = [Collision.obstacle(:sphere, Vec3.new(0.0, 0.0, -0.06), 0.01)]

      assert [] = Collision.detect_collisions(robot, positions, obstacles)
      assert [] = Collision.detect_collisions(robot, positions, obstacles, margin: 0.01)

      assert [%{link_a: :base}] =
               Collision.detect_collisions(robot, positions, obstacles, margin: 0.015)
    end

    test "checks a declared box at its declared side lengths" do
      robot = CollisionTestArm.robot()
      positions = %{shoulder: 0.0, elbow: 0.0}

      # The base box is 0.1 m along X about the origin, so it reaches x = 0.05.
      clear_of_base = [Collision.obstacle(:sphere, Vec3.new(0.07, 0.0, 0.0), 0.01)]
      touching_base = [Collision.obstacle(:sphere, Vec3.new(0.045, 0.0, 0.0), 0.01)]

      # This sphere's AABB overlaps the base's, so it reaches the narrow phase,
      # but it is 0.0141 m from the base's vertical edge at (0.05, 0.05).
      past_base_edge = [Collision.obstacle(:sphere, Vec3.new(0.06, 0.06, 0.0), 0.012)]

      assert [] = Collision.detect_collisions(robot, positions, clear_of_base)
      assert [] = Collision.detect_collisions(robot, positions, past_base_edge)
      assert [%{link_a: :base}] = Collision.detect_collisions(robot, positions, touching_base)
    end
  end

  describe "mesh collision geometry" do
    setup do
      %{robot: CollisionMeshRobot.robot(), positions: %{}}
    end

    test "resolves a relative filename against the robot application's priv directory", %{
      robot: robot
    } do
      %{collisions: [%{geometry: {:mesh, %{filename: filename}}}]} = robot.links.cube

      assert Path.type(filename) == :relative
      refute File.exists?(filename)
      assert File.exists?(Path.expand(filename, to_string(:code.priv_dir(:bb))))
    end

    test "is bounded by the mesh's box, not its bounding sphere", %{
      robot: robot,
      positions: positions
    } do
      # Inside the cube's bounding sphere (centre 0.5, 0.5, 0.5, radius 0.866)
      # but 0.15 m above the cube's top face.
      above_cube = [Collision.obstacle(:sphere, Vec3.new(0.5, 0.5, 1.2), 0.05)]
      inside_cube = [Collision.obstacle(:sphere, Vec3.new(0.9, 0.9, 0.9), 0.05)]

      # This sphere's AABB overlaps the cube's, so it reaches the narrow phase,
      # but it is 0.085 m from the cube's vertical edge at (1, 1) - inside the
      # bounding sphere, outside the box.
      past_cube_edge = [Collision.obstacle(:sphere, Vec3.new(1.06, 1.06, 0.5), 0.07)]

      assert [] = Collision.detect_collisions(robot, positions, above_cube)
      assert [] = Collision.detect_collisions(robot, positions, past_cube_edge)
      assert [%{link_a: :cube}] = Collision.detect_collisions(robot, positions, inside_cube)
    end

    test "rotates the box with the collision origin", %{robot: robot, positions: positions} do
      # turned_cube sits at x = 5 and is turned 90 degrees about Z, so the cube
      # occupies x 4..5 rather than 5..6.
      turned_into = [Collision.obstacle(:sphere, Vec3.new(4.5, 0.5, 0.5), 0.05)]
      turned_away_from = [Collision.obstacle(:sphere, Vec3.new(5.5, 0.5, 0.5), 0.05)]

      assert [%{link_a: :turned_cube}] =
               Collision.detect_collisions(robot, positions, turned_into)

      assert [] = Collision.detect_collisions(robot, positions, turned_away_from)
    end

    test "inverts the box through the mesh origin with a negative scale", %{
      robot: robot,
      positions: positions
    } do
      # mirrored_cube sits at y = 10 with scale -1, so the cube occupies
      # x -1..0, y 9..10 and z -1..0.
      inside_mirrored = [Collision.obstacle(:sphere, Vec3.new(-0.5, 9.5, -0.5), 0.05)]
      where_unmirrored = [Collision.obstacle(:sphere, Vec3.new(0.5, 10.5, 0.5), 0.05)]

      assert [%{link_a: :mirrored_cube}] =
               Collision.detect_collisions(robot, positions, inside_mirrored)

      assert [] = Collision.detect_collisions(robot, positions, where_unmirrored)
    end

    test "raises from every check when the mesh file can't be loaded" do
      robot = MissingCollisionMeshRobot.robot()
      obstacles = [Collision.obstacle(:sphere, Vec3.new(0.0, 0.0, 0.0), 0.1)]

      error =
        assert_raise CollisionMesh, fn -> Collision.detect_collisions(robot, %{}, obstacles) end

      assert error.filename ==
               Path.join(to_string(:code.priv_dir(:bb)), "meshes/does_not_exist.stl")

      assert error.reason == {:file_stat_error, :enoent}
      assert Exception.message(error) =~ error.filename

      assert_raise CollisionMesh, fn -> Collision.collides_with?(robot, %{}, obstacles) end
      assert_raise CollisionMesh, fn -> Collision.detect_self_collisions(robot, %{}) end
      assert_raise CollisionMesh, fn -> Collision.self_collision?(robot, %{}) end
    end
  end
end
