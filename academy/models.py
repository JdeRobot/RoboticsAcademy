"""
Django ORM models for Robotics Academy.

Defines the database schema for exercises, scenes, worlds,
robots, and tools used by the Robotics Academy platform.
"""

from django.db import models
from django.contrib.postgres.fields import ArrayField

StatusChoice = (
    ("ACTIVE", "ACTIVE"),
    ("INACTIVE", "INACTIVE"),
    ("PROTOTYPE", "PROTOTYPE"),
)

UniverseType = (
    ("none", "None"),
    ("gazebo", "Gazebo"),
    ("gz", "Gazebo Harmonic"),
    ("physical", "Physical"),
)

RosVersion = (("ROS", "ROS"), ("ROS2", "ROS2"))


class Driver(models.Model):
    """
    Represents a driver available in the Robotics Academy platform.

    Attributes:
        name: Unique identifier and primary key for the driver.
        base_config: Default configuration string for the driver.
    """

    name = models.CharField(max_length=50, blank=False, unique=True, primary_key=True)
    base_config = models.CharField(max_length=200, blank=False)

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"drivers"'


class Tool(models.Model):
    """
    Represents a tool available in the Robotics Academy platform.

    Attributes:
        name: Unique identifier and primary key for the tool.
        base_config: Default configuration string for the tool.
    """

    name = models.CharField(max_length=50, blank=False, unique=True, primary_key=True)
    base_config = models.CharField(max_length=200, blank=False)

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"tools"'


class Robot(models.Model):
    """
    Represents a robot available in the Robotics Academy platform.

    Attributes:
        name: Unique name identifying the robot.
        launch_file_path: Path to the ROS launch file for this robot.
        entity: Entity name used when spawning the robot.
        extra_config: Additional settings passed to the robot launcher.
        model_path: Path to the robot model.
    """

    name = models.CharField(max_length=100, blank=False, unique=True)
    launch_file_path = models.CharField(max_length=200, blank=False)
    entity = models.CharField(max_length=32, blank=False)
    extra_config = models.CharField(max_length=256, blank=False)
    model_path = models.CharField(max_length=200, blank=False)

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"robots"'


class Scene(models.Model):
    """
    Represents a simulation scene in the Robotics Academy platform.

    Attributes:
        name: Unique name identifying the scene.
        launch_file_path: Path to the ROS launch file for this scene.
        ros_version: ROS version used (ROS or ROS2).
        type: Environment type (none, gazebo, gz or physical).
        tools_supported: Tools available in this scene via SceneSupportedTools.
        model_path: Path to the scene model.
    """

    name = models.CharField(max_length=100, blank=False, unique=True)
    launch_file_path = models.CharField(max_length=200, blank=False)
    ros_version = models.CharField(max_length=4, choices=RosVersion, default="none")
    type = models.CharField(
        max_length=50, choices=UniverseType, default="none", blank=False
    )
    tools_supported = models.ManyToManyField(
        Tool, default=None, through="SceneSupportedTools"
    )
    model_path = models.CharField(max_length=200, blank=False)

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"scenes"'


class World(models.Model):
    """
    Represents a world combining a scene and one or more robots.

    Attributes:
        name: Unique name identifying the world.
        scene: Associated Scene instance.
        robots: Robot models and their starting poses via WorldRobots.
        drivers_supported: Drivers available via WorldSupportedDrivers.
    """

    name = models.CharField(max_length=100, blank=False, unique=True)
    scene = models.OneToOneField(
        Scene, default=None, on_delete=models.CASCADE, db_column="scene_id"
    )
    robots = models.ManyToManyField(Robot, default=None, through="WorldRobots")
    drivers_supported = models.ManyToManyField(
        Driver, default=None, through="WorldSupportedDrivers"
    )

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"worlds"'


# Create your models here.


class Exercise(models.Model):
    """
    Represents a Robotics Academy exercise.

    Attributes:
        exercise_id: Unique string identifier for the exercise.
        name: Human-readable name of the exercise.
        description: Short description of the exercise goals.
        tags: List of tags such as MULTILANGUAGE, stored as a Python literal.
        entrypoints: Additional entry points stored as a Python literal.
        status: Lifecycle status (ACTIVE, INACTIVE, PROTOTYPE).
        worlds: Worlds available to this exercise via ExerciseWorlds.
        tools: Tools requested by the exercise.
        drivers: Drivers requested by the exercise.
        url: Optional URL for additional exercise resources.
    """

    exercise_id = models.CharField(max_length=40, blank=False, unique=True)
    name = models.CharField(max_length=40, blank=False, unique=True)
    description = models.CharField(max_length=400, blank=False)
    tags = models.CharField(max_length=2000, default=[])
    entrypoints = models.CharField(max_length=2000, default=[])
    status = models.CharField(max_length=20, choices=StatusChoice, default="ACTIVE")
    worlds = models.ManyToManyField(World, default=None, through="ExerciseWorlds")
    tools = models.ManyToManyField(Tool, default=None, db_table='"exercises_tools"')
    drivers = models.ManyToManyField(
        Driver, default=None, db_table='"exercises_drivers"'
    )
    url = models.CharField(max_length=200, blank=True, default="")

    def __str__(self):
        return str(self.name)

    class Meta:
        db_table = '"exercises"'


class ExerciseWorlds(models.Model):
    """
    Through model linking Exercise and World with a default flag.

    Attributes:
        exercise: Related Exercise instance.
        world: Related World instance.
        is_default: Whether this world is the default for the exercise.
    """

    exercise = models.ForeignKey(Exercise, on_delete=models.CASCADE)
    world = models.ForeignKey(World, on_delete=models.CASCADE)
    is_default = models.BooleanField()

    class Meta:
        db_table = '"exercises_worlds"'


class WorldRobots(models.Model):
    """Starting poses for a robot in a world.

    The launcher gets one robot entry for each item in poses. Multiple
    poses let a world use several instances of the same robot model.
    """

    world = models.ForeignKey(World, on_delete=models.CASCADE)
    robot = models.ForeignKey(Robot, on_delete=models.CASCADE)
    poses = ArrayField(
        ArrayField(
            models.DecimalField(
                decimal_places=4, max_digits=10, default=None, blank=False
            )
        )
    )

    class Meta:
        db_table = '"worlds_robots"'


class WorldSupportedDrivers(models.Model):
    """A driver available in a world and its world-specific configuration."""

    world = models.ForeignKey(World, on_delete=models.CASCADE)
    driver = models.ForeignKey(Driver, on_delete=models.CASCADE)
    config = models.CharField(max_length=200, blank=False)

    class Meta:
        db_table = '"worlds_supported_drivers"'

    def __str__(self):
        return f"{str(self.world)}: {str(self.driver)}"


class SceneSupportedTools(models.Model):
    """Tool settings for a particular scene.

    When building the launch settings, a scene's config overrides the
    tool's base_config unless config is null or the string "None".
    """

    scene = models.ForeignKey(Scene, on_delete=models.CASCADE)
    tool = models.ForeignKey(Tool, on_delete=models.CASCADE)
    config = models.CharField(max_length=200, blank=False)

    class Meta:
        db_table = '"scenes_supported_tools"'

    def __str__(self):
        return f"{str(self.scene)}: {str(self.tool)} -> {str(self.config)}"
