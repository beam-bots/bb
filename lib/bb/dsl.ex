# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Dsl do
  @moduledoc """
  The DSL extension for describing robot properties and topologies.
  """
  alias Spark.Dsl.Entity
  alias Spark.Dsl.Section
  import BB.Unit
  import BB.Unit.Option

  @origin %Entity{
    name: :origin,
    target: BB.Dsl.Origin,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    schema: [
      roll: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the `x` axis",
        required: false,
        default: ~u(0 degree)
      ],
      pitch: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the `y` axis",
        required: false,
        default: ~u(0 degree)
      ],
      yaw: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the `z` axis",
        required: false,
        default: ~u(0 degree)
      ],
      x: [
        type: unit_type(compatible: :meter),
        doc: "translation along the `x` axis",
        required: false,
        default: ~u(0 meter)
      ],
      y: [
        type: unit_type(compatible: :meter),
        doc: "translation along the `y` axis",
        required: false,
        default: ~u(0 meter)
      ],
      z: [
        type: unit_type(compatible: :meter),
        doc: "translation along the `z` axis",
        required: false,
        default: ~u(0 meter)
      ]
    ]
  }

  @axis %Entity{
    name: :axis,
    describe: """
    Joint axis orientation specified as Euler angles.

    The axis defines the direction of rotation (for revolute joints) or
    translation (for prismatic joints). By default, the axis points along
    the Z direction. Use roll, pitch, and yaw to rotate it to the desired
    orientation.
    """,
    target: BB.Dsl.Axis,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    schema: [
      roll: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the X axis",
        required: false,
        default: ~u(0 degree)
      ],
      pitch: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the Y axis",
        required: false,
        default: ~u(0 degree)
      ],
      yaw: [
        type: unit_type(compatible: :degree),
        doc: "rotation around the Z axis",
        required: false,
        default: ~u(0 degree)
      ]
    ]
  }

  @dynamics %Entity{
    name: :dynamics,
    describe: """
    An element specifying physical properties of the joint. These values are used to specify modeling properties of the joint, particularly useful for simulation.
    """,
    target: BB.Dsl.Dynamics,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    schema: [
      damping: [
        type:
          {:or,
           [
             unit_type(compatible: :newton_second_per_meter),
             unit_type(compatible: :newton_meter_second_per_degree)
           ]},
        doc: "The physical damping value of the joint",
        required: false
      ],
      friction: [
        type: {:or, [unit_type(compatible: :newton), unit_type(compatible: :newton_meter)]},
        doc: "The physical static friction value of the joint",
        required: false
      ]
    ]
  }

  @limit %Entity{
    name: :limit,
    describe: "Limits applied to joint movement",
    target: BB.Dsl.Limit,
    imports: [BB.Unit, BB.Dsl.ParamRef],
    schema: [
      lower: [
        type: {:or, [unit_type(compatible: :degree), unit_type(compatible: :meter)]},
        doc: "The lower joint limit",
        required: false
      ],
      upper: [
        type: {:or, [unit_type(compatible: :degree), unit_type(compatible: :meter)]},
        doc: "The upper joint limit",
        required: false
      ],
      effort: [
        type: {:or, [unit_type(compatible: :newton), unit_type(compatible: :newton_meter)]},
        doc:
          "The maximum effort - both positive and negative - that can be commanded to the joint",
        required: true
      ],
      velocity: [
        type:
          {:or,
           [
             unit_type(compatible: :degree_per_second),
             unit_type(compatible: :meter_per_second)
           ]},
        doc: "Maximum velocity - both positive and negative - that can be commanded to the joint",
        required: true
      ],
      acceleration: [
        type:
          {:or,
           [
             unit_type(compatible: :degree_per_square_second),
             unit_type(compatible: :meter_per_square_second)
           ]},
        doc:
          "Maximum acceleration - both positive and negative - that can be commanded to the joint. Optional; when omitted, motion timing assumes a rectangular velocity profile.",
        required: false
      ]
    ]
  }

  @param %Entity{
    name: :param,
    describe: "A runtime-adjustable parameter.",
    target: BB.Dsl.Param,
    identifier: :name,
    args: [:name],
    imports: [BB.Unit],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the parameter"
      ],
      type: [
        type: {:custom, BB.Parameter.Type, :validate, []},
        required: true,
        doc:
          "The parameter value type (:float, :integer, :boolean, :string, :atom, or {:unit, unit_type})"
      ],
      default: [
        type: :any,
        required: false,
        doc: "Default value for the parameter"
      ],
      min: [
        type: {:or, [:number, {:struct, Localize.Unit}]},
        required: false,
        doc:
          "Smallest value the parameter accepts. Only for numeric types: a number for `:float`/`:integer`, a unit for `{:unit, unit_type}`"
      ],
      max: [
        type: {:or, [:number, {:struct, Localize.Unit}]},
        required: false,
        doc:
          "Largest value the parameter accepts. Only for numeric types: a number for `:float`/`:integer`, a unit for `{:unit, unit_type}`"
      ],
      doc: [
        type: :string,
        required: false,
        doc: "Documentation for the parameter"
      ]
    ]
  }

  @transmission %Entity{
    name: :transmission,
    describe: """
    A mechanical transmission between this attachment (actuator or sensor)
    and its joint.

    Only joint-attached sensors may declare one: a `transmission` on a
    robot-level or link-level sensor fails the compile.

    Captures the relationship between joint-space and this attachment's
    own coordinate space: gear reduction, zero-offset, and polarity.
    Actuators with a non-identity transmission have URDF equivalents via
    `<transmission>` (the actuator name and joint name name the pairing).
    Sensor-side transmissions are a BB extension and do not round-trip
    through URDF.
    """,
    target: BB.Dsl.Transmission,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    schema: [
      reduction: [
        type: {:or, [:float, {:struct, BB.Dsl.ParamRef}]},
        doc:
          "Gear ratio between attachment and joint. A reduction of `n` means the attachment rotates `n` times for one rotation of the joint. Defaults to `1.0` (direct drive). May be a `param/1` reference.",
        required: false,
        default: 1.0
      ],
      offset: [
        type: {:or, [unit_type(compatible: :degree), unit_type(compatible: :meter)]},
        doc:
          "Zero-point offset between joint frame and attachment frame: the joint angle (or linear position) corresponding to the attachment's zero. May be a `param/1` reference.",
        required: false
      ],
      reversed?: [
        type: {:or, [:boolean, {:struct, BB.Dsl.ParamRef}]},
        doc:
          "Whether the attachment's motion is reversed relative to joint motion. May be a `param/1` reference.",
        required: false,
        default: false
      ]
    ]
  }

  @estimator_input %Entity{
    name: :input,
    describe: """
    Declares an input source for a cross-sensor estimator.

    Multi-input estimators must mark exactly one input as the driver
    (`driver?: true`). The driver's arrival triggers fan-in: the framework
    snapshots the most recent non-driver inputs and dispatches them
    together. Stale non-drivers (older than the estimator's `sync_tolerance`)
    cause the dispatch to be dropped instead.

    Single-input link-nested estimators may declare one `input` without
    `driver?:`. Sensor-nested estimators omit `input` entirely - the parent
    sensor's output is implicitly consumed.
    """,
    target: BB.Dsl.Estimator.Input,
    identifier: :name,
    args: [:name, :path],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A name used to key this input within `handle_input/2`'s payload map"
      ],
      path: [
        type: {:wrap_list, :atom},
        required: true,
        doc: "The full pubsub path of the source (e.g. `[:sensor, :base_link, :imu]`)"
      ],
      driver?: [
        type: :boolean,
        required: false,
        default: false,
        doc:
          "When `true`, this input drives dispatch: the framework fires `handle_input/2` whenever a message arrives on this path, fanning in the most-recent value of every other input."
      ],
      max_input_age: [
        type: unit_type(compatible: :second),
        required: false,
        doc:
          "The maximum age an envelope on this path may have before it is discarded and the estimator transitions to `:degraded` with reason `:stale_input`. Overrides the estimator's `max_input_age`. Omit to inherit it."
      ]
    ]
  }

  @estimator_output %Entity{
    name: :output,
    describe: """
    Declares a named output on a multi-output estimator.

    Single-output estimators default to a conventional `:out` output that
    routes to the estimator's natural path - no `output` block is needed.
    Multi-output estimators (e.g. a Kalman filter emitting both a pose and
    a velocity) declare each one explicitly so subscribers can address them
    by name.
    """,
    target: BB.Dsl.Estimator.Output,
    identifier: :name,
    args: [:name],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "The output name. Match this in `{:reply, [{name, message}], state}` replies."
      ],
      path: [
        type: {:wrap_list, :atom},
        required: false,
        doc:
          "Override the auto-derived output path. Defaults to the estimator's natural path suffixed with the output name."
      ]
    ]
  }

  @estimator_health_schema [
    max_input_age: [
      type: unit_type(compatible: :second),
      required: false,
      doc:
        "The maximum age an input envelope may have when it arrives. Older envelopes are discarded before `handle_input/2` is called and the estimator transitions to `:degraded` with reason `:stale_input`. Individual `input` blocks may override this. Independent of `latency_budget`, which measures callback execution rather than input age."
    ],
    latency_budget: [
      type: unit_type(compatible: :second),
      required: false,
      doc:
        "Time budget per input dispatch. If `handle_input/2` takes longer than this, the estimator transitions to `:degraded` and (if configured) the `on_degraded` command fires."
    ],
    lost_after: [
      type: unit_type(compatible: :second),
      required: false,
      doc:
        "If no driver input arrives within this duration, the estimator transitions to `:lost` and (if configured) the `on_lost` command fires. Non-driver inputs do not reset the timer."
    ],
    recover_after: [
      type: :pos_integer,
      required: false,
      default: 1,
      doc:
        "Number of consecutive in-budget completions required before transitioning from `:degraded` back to `:healthy`. Hysteresis to prevent flapping."
    ],
    on_degraded: [
      type: :atom,
      required: false,
      doc:
        "Name of a command to fire when the estimator transitions into `:degraded`. The command receives `%{estimator: name, reason: atom, source_path: [atom] | nil, previous_state: atom, new_state: :degraded}`."
    ],
    on_lost: [
      type: :atom,
      required: false,
      doc:
        "Name of a command to fire when the estimator transitions into `:lost`. Receives the same metadata shape as `on_degraded`."
    ],
    on_recovered: [
      type: :atom,
      required: false,
      doc:
        "Name of a command to fire when the estimator transitions back to `:healthy`. Receives the same metadata shape as `on_degraded`."
    ]
  ]

  @sensor_nested_estimator %Entity{
    name: :estimator,
    describe: """
    A state estimator that consumes its parent sensor's output and publishes
    derived state in the sensor's own frame.

    Within-sensor fusion form. The parent sensor's output is the implicit
    input - no `input` blocks are allowed here. To consume multiple
    sources, declare the estimator at the link level instead.

    See `BB.Estimator` for the behaviour contract.
    """,
    target: BB.Dsl.Estimator,
    identifier: :name,
    args: [:name, :child_spec],
    imports: [BB.Unit, BB.Dsl.ParamRef],
    entities: [outputs: [@estimator_output]],
    schema:
      [
        name: [
          type: :atom,
          required: true,
          doc: "A unique name for the estimator"
        ],
        child_spec: [
          type:
            {:or,
             [{:behaviour, BB.Estimator}, {:tuple, [{:behaviour, BB.Estimator}, :keyword_list]}]},
          required: true,
          doc:
            "The child specification for the estimator process. Either a module or `{module, keyword_list}`"
        ]
      ] ++ @estimator_health_schema
  }

  @link_nested_estimator %Entity{
    name: :estimator,
    describe: """
    A state estimator that consumes one or more explicitly declared input
    streams and publishes derived state in the parent link's frame.

    Cross-sensor fusion form. Each `input` block names a source path; for
    multi-input estimators exactly one input must be marked `driver?: true`
    to drive dispatch.

    See `BB.Estimator` for the behaviour contract.
    """,
    target: BB.Dsl.Estimator,
    identifier: :name,
    args: [:name, :child_spec],
    imports: [BB.Unit, BB.Dsl.ParamRef],
    entities: [inputs: [@estimator_input], outputs: [@estimator_output]],
    schema:
      [
        name: [
          type: :atom,
          required: true,
          doc: "A unique name for the estimator"
        ],
        child_spec: [
          type:
            {:or,
             [{:behaviour, BB.Estimator}, {:tuple, [{:behaviour, BB.Estimator}, :keyword_list]}]},
          required: true,
          doc:
            "The child specification for the estimator process. Either a module or `{module, keyword_list}`"
        ],
        sync_tolerance: [
          type: unit_type(compatible: :second),
          required: false,
          doc:
            "For multi-input estimators, the maximum age a non-driver input may have relative to the driver before its dispatch is dropped. Omit for unbounded tolerance (always dispatch with the latest snapshot)."
        ]
      ] ++ @estimator_health_schema
  }

  @sensor %Entity{
    name: :sensor,
    describe: "A sensor attached to the robot, a link, or a joint.",
    target: BB.Dsl.Sensor,
    identifier: :name,
    args: [:name, :child_spec],
    imports: [BB.Dsl.ParamRef],
    entities: [transmission: [@transmission], estimators: [@sensor_nested_estimator]],
    singleton_entity_keys: [:transmission],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the sensor"
      ],
      child_spec: [
        type:
          {:or, [{:behaviour, BB.Sensor}, {:tuple, [{:behaviour, BB.Sensor}, :keyword_list]}]},
        required: true,
        doc:
          "The child specification for the sensor process. Either a module or `{module, keyword_list}`"
      ]
    ]
  }

  @actuator %Entity{
    name: :actuator,
    describe: "An actuator attached to a joint.",
    target: BB.Dsl.Actuator,
    identifier: :name,
    args: [:name, :child_spec],
    imports: [BB.Dsl.ParamRef],
    entities: [transmission: [@transmission]],
    singleton_entity_keys: [:transmission],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the actuator"
      ],
      child_spec: [
        type:
          {:or, [{:behaviour, BB.Actuator}, {:tuple, [{:behaviour, BB.Actuator}, :keyword_list]}]},
        required: true,
        doc:
          "The child specification for the actuator process. Either a module or `{module, keyword_list}`"
      ]
    ]
  }

  @joint %Entity{
    name: :joint,
    describe: """
    A kinematic joint between a parent link and a child link.
    """,
    target: BB.Dsl.Joint,
    identifier: :name,
    imports: [BB.Unit, BB.Dsl.ParamRef],
    args: [:name],
    entities: [
      link: [],
      origin: [
        %{
          @origin
          | describe: """
            This is the transform from the parent link to the child link. The joint is located at the origin of the child link, as shown in the figure above
            """
        }
      ],
      axis: [
        %{
          @axis
          | describe: """
            The joint axis specified in the joint frame.

            What it means depends on the joint type:

            - `:revolute` and `:continuous` rotate about it; `:prismatic` translates along it. Optional for all three, defaulting to Z.
            - `:planar` uses it as the **surface normal** of the plane the joint moves in, so it is **required** — an empty `axis` block gives the horizontal plane a ground vehicle wants.
            - `:fixed` and `:floating` do not use it, and providing one is an error. A floating joint has all six degrees of freedom and no distinguished direction, so there would be nothing for an axis to describe.
            """
        }
      ],
      dynamics: [@dynamics],
      limit: [@limit],
      sensors: [@sensor],
      actuators: [@actuator]
    ],
    recursive_as: :joints,
    singleton_entity_keys: [:dynamics, :origin, :axis, :link, :limit],
    schema: [
      name: [
        type: :atom,
        required: false,
        doc: "A unique name for the joint"
      ],
      type: [
        type: {:in, [:revolute, :continuous, :prismatic, :fixed, :floating, :planar]},
        doc: """
        Specifies the type of joint, which determines its degrees of freedom:
        `:fixed` has none, `:revolute`, `:continuous` and `:prismatic` have one,
        `:planar` has three (two in-plane translations and a rotation about the
        plane normal), and `:floating` has all six. See `BB.Robot.State` for the
        configuration shape each type carries.
        """
      ]
    ]
  }

  @box %Entity{
    name: :box,
    describe: "Box geometry",
    target: BB.Dsl.Box,
    imports: [BB.Unit],
    schema: [
      x: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The full length of the side along the X axis (not a half-extent)",
        required: true
      ],
      y: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The full length of the side along the Y axis (not a half-extent)",
        required: true
      ],
      z: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The full length of the side along the Z axis (not a half-extent)",
        required: true
      ]
    ]
  }

  @cylinder %Entity{
    name: :cylinder,
    describe: """
    A cylindrical geometry

    The origin of the cylinder is the center.
    """,
    target: BB.Dsl.Cylinder,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit],
    schema: [
      radius: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The distance from the center to the circumference",
        required: true
      ],
      height: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The height of the cylinder",
        required: true
      ]
    ]
  }

  @sphere %Entity{
    name: :sphere,
    describe: """
    A spherical geometry

    The origin of the sphere is its center.
    """,
    target: BB.Dsl.Sphere,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit],
    schema: [
      radius: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The distance from the center of the sphere to your edge",
        required: true
      ]
    ]
  }

  @capsule %Entity{
    name: :capsule,
    describe: """
    A capsule geometry (cylinder with hemispherical caps).

    The origin of the capsule is the centre of the cylindrical portion.
    The height is the distance between the centres of the hemispherical caps.
    Total extent is height + 2 * radius.
    """,
    target: BB.Dsl.Capsule,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit],
    schema: [
      radius: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The radius of the capsule (cylinder and hemispherical caps)",
        required: true
      ],
      height: [
        type: unit_type(compatible: :meter, min: ~u(0 meter)),
        doc: "The height of the cylindrical portion (between cap centres)",
        required: true
      ]
    ]
  }

  @mesh %Entity{
    name: :mesh,
    describe: """
    A mesh object specified by a filename

    Collision checking reads STL files (binary or ASCII) only, and bounds the
    mesh by the axis-aligned box of its vertices in the mesh's own frame, so
    the box turns with the link. It resolves a relative `filename` against
    the priv directory (`:code.priv_dir/1`) of the application that defines
    the robot module, and uses an absolute one as it is. A collision check
    raises `BB.Error.Invalid.CollisionMesh` if the file can't be loaded.

    The URDF exporter writes `filename` exactly as declared.
    """,
    target: BB.Dsl.Mesh,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit],
    schema: [
      filename: [
        type: :string,
        doc:
          "The path to the 3D model. Collision checking resolves a relative path against the robot application's priv directory",
        required: true
      ],
      scale: [
        type: {:custom, BB.Dsl.Mesh, :validate_scale, []},
        doc:
          "A non-zero scale factor for the mesh, applied to every axis. A negative scale inverts it through its origin rather than mirroring it in one plane",
        required: false,
        default: 1
      ]
    ]
  }

  @color %Entity{
    name: :color,
    describe: """
    The color of the material
    """,
    target: BB.Dsl.Color,
    identifier: {:auto, :unique_integer},
    schema: [
      red: [
        type: {:custom, BB.Dsl.Color, :validate, []},
        doc: "The red element of the color",
        required: true
      ],
      green: [
        type: {:custom, BB.Dsl.Color, :validate, []},
        doc: "The green element of the color",
        required: true
      ],
      blue: [
        type: {:custom, BB.Dsl.Color, :validate, []},
        doc: "The blue element of the color",
        required: true
      ],
      alpha: [
        type: {:custom, BB.Dsl.Color, :validate, []},
        doc: "The alpha element of the color",
        required: false,
        default: 1
      ]
    ]
  }

  @texture %Entity{
    name: :texture,
    describe: """
    A texture to apply to the material
    """,
    target: BB.Dsl.Texture,
    identifier: {:auto, :unique_integer},
    schema: [
      filename: [
        type: :string,
        doc: "The image file to use",
        required: true
      ]
    ]
  }

  @material %Entity{
    name: :material,
    describe: """
    The material of the visual element
    """,
    target: BB.Dsl.Material,
    identifier: {:auto, :unique_integer},
    entities: [color: [@color], texture: [@texture]],
    singleton_entity_keys: [:color, :texture],
    schema: [
      name: [
        type: :atom,
        doc: "The name of the material",
        required: false
      ]
    ]
  }

  @visual %Entity{
    name: :visual,
    describe: """
    Visual attributes for a link.
    """,
    target: BB.Dsl.Visual,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit],
    entities: [
      geometry: [@box, @cylinder, @sphere, @capsule, @mesh],
      material: [@material],
      origin: [
        %{
          @origin
          | describe:
              "The refrence frame of the visual element with respect to the reference frame of the link"
        }
      ]
    ],
    singleton_entity_keys: [:geometry, :material, :origin]
  }

  @inertia %Entity{
    name: :inertia,
    describe: """
    How the link resists rotational motion.
    """,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    target: BB.Dsl.Inertia,
    schema: [
      ixx: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Resistance to rotation around the x-axis",
        required: true
      ],
      iyy: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Resistance to rotation around the y-axis",
        required: true
      ],
      izz: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Resistance to rotation around the z-axis",
        required: true
      ],
      ixy: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Coupling between the x and y axes",
        required: true
      ],
      ixz: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Coupling between the x and z axes",
        required: true
      ],
      iyz: [
        type: unit_type(compatible: :kilogram_square_meter),
        doc: "Coupling between the y and z axes",
        required: true
      ]
    ]
  }

  @inertial %Entity{
    name: :inertial,
    describe: """
    A link's mass, position of it's center of mass and it's central inertia properties
    """,
    target: BB.Dsl.Inertial,
    identifier: {:auto, :unique_integer},
    imports: [BB.Unit, BB.Dsl.ParamRef],
    entities: [
      origin: [
        %{
          @origin
          | describe:
              "Specifies where the link's center of mass is located, relative to the link's reference frame"
        }
      ],
      inertia: [@inertia]
    ],
    singleton_entity_keys: [:origin, :inertia],
    schema: [
      mass: [
        type: unit_type(compatible: :kilogram),
        doc: "The mass of the link",
        required: true
      ]
    ]
  }

  @collision %Entity{
    name: :collision,
    describe: """
    The collision properties of a link.
    """,
    target: BB.Dsl.Collision,
    imports: [BB.Unit],
    entities: [
      origin: [
        %{
          @origin
          | describe:
              "The refrence frame of the collision element, relative to the reference frame of the link"
        }
      ],
      geometry: [@box, @cylinder, @sphere, @capsule, @mesh]
    ],
    singleton_entity_keys: [:origin, :geometry],
    schema: [
      name: [
        type: :atom,
        doc: "An optional name of the link geometry",
        required: false
      ]
    ]
  }

  @link %Entity{
    name: :link,
    describe: """
    A kinematic link (ie solid body).
    """,
    target: BB.Dsl.Link,
    identifier: :name,
    imports: [BB.Unit, BB.Dsl.ParamRef],
    args: [:name],
    recursive_as: :link,
    entities: [
      joints: [],
      inertial: [@inertial],
      visual: [@visual],
      collisions: [@collision],
      sensors: [@sensor],
      estimators: [@link_nested_estimator]
    ],
    singleton_entity_keys: [:visual, :inertial],
    schema: [
      name: [
        type: :atom,
        doc: "The name of the link"
      ]
    ]
  }

  @joint_history %Entity{
    name: :joint_history,
    describe: """
    How much joint-state history the robot keeps.

    Every joint configuration the runtime receives is recorded against the
    `monotonic_time` of the message that carried it, so the robot can answer
    "where was every joint at time T?" with
    `BB.Robot.State.get_all_configurations_at/2`. That is what lets a consumer
    with latency of its own - a camera frame that took 40ms to decode, say -
    be paired with the pose the robot had when it was captured, rather than
    whatever pose it has by the time the frame arrives.

    History is on by default, so declaring this is only necessary to change
    it. `joint_history false` turns it off; with it off, no other option
    matters and none needs a value.

    A joint that sends nothing new is taken not to have moved: a lookup later
    than a joint's newest sample returns that sample rather than an error.
    Lookups in the future, or older than a joint's oldest retained sample, are
    errors.
    """,
    examples: [
      """
      settings do
        joint_history false
      end
      """,
      """
      settings do
        joint_history do
          keep ~u(30 second)
          max_gap ~u(250 millisecond)
        end
      end
      """
    ],
    target: BB.Dsl.JointHistory,
    args: [{:optional, :enabled?, %BB.Dsl.JointHistory{}.enabled?}],
    schema: [
      enabled?: [
        type: :boolean,
        default: %BB.Dsl.JointHistory{}.enabled?,
        doc:
          "Whether joint-state history is recorded at all. When `false`, `BB.Robot.State.get_all_configurations_at/2` returns an error and the other options are ignored."
      ],
      keep: [
        type: unit_type(compatible: :second, min: ~u(0 second)),
        default: %BB.Dsl.JointHistory{}.keep,
        doc:
          "How far back each joint's history reaches, measured from that joint's newest sample. Older samples are discarded as new ones arrive, except the newest sample before the cutoff, which is kept so a joint that has been still for longer than `keep` can still be answered for."
      ],
      interpolation?: [
        type: :boolean,
        default: %BB.Dsl.JointHistory{}.interpolation?,
        doc:
          "Whether a lookup between two samples interpolates between them. When `false`, it returns the earlier sample - the joint's configuration as last reported. Revolute and prismatic joints interpolate linearly, continuous joints along the shorter arc, planar joints linearly in `x`/`y` and along the shorter arc in `theta`, and floating joints linearly in translation and by slerp in rotation."
      ],
      max_gap: [
        type: unit_type(compatible: :second, min: ~u(0 second)),
        default: %BB.Dsl.JointHistory{}.max_gap,
        doc:
          "The largest gap between two samples that is interpolated across. Wider gaps return the earlier sample instead. Many joint-state producers only publish when a joint moves, so a wide gap usually means the joint was still and then moved - interpolating across it would invent a slow motion that never happened. Ignored when `interpolation?` is `false`."
      ]
    ]
  }

  @settings %Section{
    name: :settings,
    describe: "System-wide settings",
    entities: [@joint_history],
    singleton_entity_keys: [:joint_history],
    schema: [
      name: [
        type: :atom,
        required: false,
        doc: "The name of the robot, defaults to the name of the defining module"
      ],
      registry_module: [
        type: :module,
        doc: "The registry module to use",
        required: false,
        default: Registry
      ],
      registry_options: [
        type: :keyword_list,
        doc:
          "Options passed to Registry.start_link/1. Defaults to `[partitions: System.schedulers_online()]` at runtime.",
        required: false
      ],
      supervisor_module: [
        type: :module,
        doc: "The supervisor module to use",
        required: false,
        default: Supervisor
      ],
      parameter_store: [
        type:
          {:or,
           [
             {:behaviour, BB.Parameter.Store},
             {:tuple, [{:behaviour, BB.Parameter.Store}, :keyword_list]}
           ]},
        doc: "Optional parameter persistence backend. Use a module or `{Module, opts}` tuple.",
        required: false
      ],
      topology_max_restarts: [
        type: :non_neg_integer,
        doc:
          "Maximum restarts allowed in the topology supervisor before it gives up and the robot force-disarms.",
        required: false,
        default: 3
      ],
      topology_max_seconds: [
        type: :pos_integer,
        doc: "Time window (in seconds) over which `topology_max_restarts` is counted.",
        required: false,
        default: 5
      ],
      sensor_max_restarts: [
        type: :non_neg_integer,
        doc:
          "Maximum restarts allowed in the supervisor grouping a sensor with its nested estimators before it gives up and the failure escalates to the sensor's link, joint or robot-level supervisor. Sensors without nested estimators have no such supervisor.",
        required: false,
        default: 3
      ],
      sensor_max_seconds: [
        type: :pos_integer,
        doc: "Time window (in seconds) over which `sensor_max_restarts` is counted.",
        required: false,
        default: 5
      ]
    ]
  }

  @sensors %Section{
    name: :sensors,
    describe: "Robot-level sensors",
    entities: [@sensor]
  }

  @controller %Entity{
    name: :controller,
    describe: "A controller process at the robot level.",
    target: BB.Dsl.Controller,
    identifier: :name,
    args: [:name, :child_spec],
    imports: [BB.Dsl.ParamRef, BB.Controller.Action],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the controller"
      ],
      child_spec: [
        type:
          {:or,
           [{:behaviour, BB.Controller}, {:tuple, [{:behaviour, BB.Controller}, :keyword_list]}]},
        required: true,
        doc:
          "The child specification for the controller process. Either a module or `{module, keyword_list}`"
      ],
      simulation: [
        type: {:in, [:omit, :mock, :start]},
        default: :omit,
        doc:
          "Behaviour in simulation mode: :omit (don't start), :mock (start no-op mock), :start (start real controller)"
      ]
    ]
  }

  @controllers %Section{
    name: :controllers,
    describe: "Robot-level controllers",
    entities: [@controller],
    imports: [BB.Dsl.ParamRef]
  }

  @command_argument %Entity{
    name: :argument,
    describe: "An argument for the command.",
    target: BB.Dsl.Command.Argument,
    identifier: :name,
    args: [:name, :type],
    docs: """
    Command arguments support flexible type specifications:

    - Simple types: `:float`, `:integer`, `:boolean`, `:atom`, `:string`
    - Enums: `{:in, [:value1, :value2]}`
    - Maps: `{:map, [x: [type: :float, required: true]]}`
    - Modules: `MyModule`
    """,
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the argument"
      ],
      type: [
        type: :any,
        required: true,
        doc: "The type of the argument"
      ],
      required: [
        type: :boolean,
        required: false,
        default: false,
        doc: "Whether this argument is required"
      ],
      default: [
        type: :any,
        required: false,
        doc: "Default value if not provided"
      ],
      doc: [
        type: :string,
        required: false,
        doc: "Documentation for the argument"
      ]
    ]
  }

  @command %Entity{
    name: :command,
    describe: """
    A command that can be executed on the robot.

    Commands follow the Goal → Feedback → Result pattern and integrate with
    the robot's state machine to control when they can run.
    """,
    target: BB.Dsl.Command,
    identifier: :name,
    args: [:name],
    imports: [BB.Dsl.ParamRef],
    entities: [arguments: [@command_argument]],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the command"
      ],
      handler: [
        type:
          {:or, [{:behaviour, BB.Command}, {:tuple, [{:behaviour, BB.Command}, :keyword_list]}]},
        required: true,
        doc:
          "The handler module implementing the `BB.Command` behaviour. Either a module or `{module, keyword_list}` for parameterised options"
      ],
      timeout: [
        type: {:or, [:pos_integer, {:in, [:infinity]}]},
        required: false,
        default: :infinity,
        doc: "Timeout for command execution in milliseconds"
      ],
      allowed_states: [
        type: {:wrap_list, :atom},
        required: false,
        default: [:idle],
        doc:
          "Robot states in which this command can run. Use `:*` for all states (except `:disarmed`). Use `:disarmed` explicitly if the command should run when disarmed. A `disarm`-flagged command runs from any armed state, so for it this only decides whether it runs while disarmed."
      ],
      category: [
        type: :atom,
        required: false,
        default: :default,
        doc:
          "The command category for concurrency control. Commands in the same category are limited by that category's concurrency_limit. A `disarm`-flagged command ignores the limit."
      ],
      cancel: [
        type: {:wrap_list, :atom},
        required: false,
        default: [],
        doc:
          "Categories of commands this command can cancel when starting. Use `:*` to cancel all running commands, or a list of specific categories. Empty list (default) means the command will error if its category is at capacity. This command starts once the cancelled commands have stopped, and its caller waits for that while the runtime keeps answering. They are stopped together, and any blocked in a callback are killed after the robot's `:cancel_timeout` (3 seconds by default). If the robot is disarmed or re-armed meanwhile, this command is refused with `{:error, :safety_state_changed}`, and if a disarm, or another command that cancels its category, arrives meanwhile, it is refused with `BB.Error.State.Preempted`. The cancelled commands are stopped, and any command waiting to start in a cancelled category refused, even if this command is then refused because its own category is still full. A `disarm`-flagged command cancels every running command whatever this says, and no other command's `cancel` can cancel it."
      ],
      arm: [
        type: :boolean,
        required: false,
        default: false,
        doc:
          "If `true`, this command becomes the canonical arming command — `BB.Safety.arm/1` dispatches it via the runtime instead of flipping state directly. Only one command per robot may set this flag. Implicit for commands using `BB.Command.Arm` as the handler."
      ],
      disarm: [
        type: :boolean,
        required: false,
        default: false,
        doc:
          "If `true`, this command becomes the canonical disarming command — `BB.Safety.disarm/2` dispatches it via the runtime instead of flipping state directly. Only one command per robot may set this flag. Implicit for commands using `BB.Command.Disarm` as the handler."
      ]
    ]
  }

  @category %Entity{
    name: :category,
    describe: """
    A command category for grouping commands with concurrent execution limits.

    Categories define logical groups of commands (e.g., `:motion`, `:sensing`,
    `:auxiliary`) with configurable concurrency limits. Commands in different
    categories can run concurrently, while commands in the same category are
    limited to the category's `concurrency_limit`.
    """,
    target: BB.Dsl.Category,
    identifier: :name,
    args: [:name],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the category"
      ],
      doc: [
        type: :string,
        required: false,
        doc: "Documentation describing this category"
      ],
      concurrency_limit: [
        type: :pos_integer,
        required: false,
        default: 1,
        doc: "Maximum number of commands in this category that can run concurrently"
      ]
    ]
  }

  @commands %Section{
    name: :commands,
    describe: "Robot commands with Goal → Feedback → Result semantics",
    entities: [@category, @command]
  }

  @state %Entity{
    name: :state,
    describe: """
    A custom operational state for the robot.

    States define the operational context the robot can be in. Commands specify
    which states they can run in via `allowed_states`, and can transition to new
    states via `next_state:` in their result.
    """,
    target: BB.Dsl.State,
    identifier: :name,
    args: [:name],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the state"
      ],
      doc: [
        type: :string,
        required: false,
        doc: "Documentation describing this state"
      ]
    ]
  }

  @states %Section{
    name: :states,
    describe: """
    Custom operational states for the robot.

    The built-in states (`:idle` and `:disarmed`) are always available, as is
    the robot's pre-disarm state (see `pre_disarm_state`).
    Define additional states here and use commands to transition between
    them. Commands can specify which states they're allowed to run in via
    `allowed_states`.

    `:disarming` and `:error` are reserved — they belong to `BB.Safety`, and
    defining a state with either name is a compile error.

    The robot is in its pre-disarm state, named by `pre_disarm_state`, from
    when its disarm command starts until it ends. Only commands that
    list it in `allowed_states` can run then, and each starts only once the
    commands the disarm cancelled have stopped.
    """,
    entities: [@state],
    schema: [
      initial_state: [
        type: :atom,
        required: false,
        default: :idle,
        doc: "The initial operational state when the robot starts"
      ],
      pre_disarm_state: [
        type: :atom,
        required: false,
        default: BB.Dsl.State.default_pre_disarm_name(),
        doc:
          "The state the robot is in from when its disarm command starts until it ends, so the command can do pre-disarm work such as moving to a home position. Only commands that list it in `allowed_states` can run then, and `:*` doesn't include it. The disarm command takes a slot in its own category, so while that category allows one command at a time, put those commands in another. It can't be a state declared here, a built-in state, or a reserved one, and commands can't transition to it."
      ]
    ]
  }

  @param_group %Entity{
    name: :group,
    describe: "A group of runtime-adjustable parameters.",
    target: BB.Dsl.ParamGroup,
    identifier: :name,
    args: [:name],
    recursive_as: :groups,
    entities: [
      params: [@param],
      groups: []
    ],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the parameter group"
      ],
      doc: [
        type: :string,
        required: false,
        doc: "Documentation for the parameter group"
      ]
    ]
  }

  @bridge %Entity{
    name: :bridge,
    describe: """
    A parameter protocol bridge for remote access.

    Bridges expose robot parameters to remote clients (GCS, web UI, etc.)
    and receive parameter updates from them. They implement `BB.Bridge`.

    ## Example

        parameters do
          bridge :mavlink, {BBMavLink.ParameterBridge, conn: "/dev/ttyACM0"}
          bridge :phoenix, {BBPhoenix.ParameterBridge, url: "ws://gcs.local/socket"}
        end
    """,
    target: BB.Dsl.Bridge,
    identifier: :name,
    args: [:name, :child_spec],
    schema: [
      name: [
        type: :atom,
        required: true,
        doc: "A unique name for the bridge"
      ],
      child_spec: [
        type:
          {:or, [{:behaviour, BB.Bridge}, {:tuple, [{:behaviour, BB.Bridge}, :keyword_list]}]},
        required: true,
        doc:
          "The child specification for the bridge process. Either a module or `{module, keyword_list}`"
      ],
      simulation: [
        type: {:in, [:omit, :mock, :start]},
        default: :omit,
        doc:
          "Behaviour in simulation mode: :omit (don't start), :mock (start no-op mock), :start (start real bridge)"
      ]
    ]
  }

  @parameters %Section{
    name: :parameters,
    describe: """
    Runtime-adjustable parameters for the robot.

    Parameters provide a way to configure robot behaviour at runtime without
    recompilation. They support validation, change notifications via PubSub,
    and optional persistence.

    ## Example

        parameters do
          group :motion do
            param :max_linear_speed, type: :float, default: 1.0,
              min: 0.0, max: 10.0, doc: "Max velocity in m/s"
            param :max_angular_speed, type: :float, default: 0.5
          end

          group :safety do
            param :collision_distance, type: :float, default: 0.3
          end
        end
    """,
    entities: [@param_group, @param, @bridge]
  }

  @topology %Section{
    name: :topology,
    describe: "Robot topology",
    entities: [@link, @joint]
  }

  use Spark.Dsl.Extension,
    sections: [@topology, @settings, @sensors, @controllers, @commands, @parameters, @states],
    transformers: [
      __MODULE__.DefaultNameTransformer,
      __MODULE__.TopologyTransformer,
      __MODULE__.ValidateLimitUnitsTransformer,
      __MODULE__.ValidateSensorTransmissionsTransformer,
      __MODULE__.SupervisorTransformer,
      __MODULE__.UniquenessTransformer,
      __MODULE__.ValidateChildSpecBehavioursTransformer,
      __MODULE__.ValidateEstimatorsTransformer,
      __MODULE__.RobotTransformer,
      __MODULE__.CommandTransformer,
      __MODULE__.ParameterTransformer,
      __MODULE__.StateTransformer,
      __MODULE__.CategoryTransformer,
      __MODULE__.WildcardExpansionTransformer,
      __MODULE__.ValidateStateRefsTransformer,
      __MODULE__.ValidateCategoryRefsTransformer,
      __MODULE__.ValidateParamRefsTransformer
    ],
    verifiers: [
      __MODULE__.Verifiers.ValidateChildSpecs,
      __MODULE__.Verifiers.ValidatePositionFeedback
    ]
end
