"""
API views for Robotics Academy.
"""

import base64
import json
import ast
from django.http import JsonResponse
import subprocess
import sys
from django.views.decorators.csrf import csrf_exempt
from rest_framework.decorators import api_view

from academy.exceptions import (
    ResourceAlreadyExistsHelpers,
)
from academy.project_view import EntryEncoder, exists_in_helpers
from academy.serializers import FileContentSerializer

from .error_handler import error_wrapper
from .templates import select_template
from .models import (
    Exercise,
    World,
    ExerciseWorlds,
    WorldRobots,
    SceneSupportedTools,
    Tool,
)
from .project_view import is_binary_mimetype
from rest_framework.response import Response


@csrf_exempt
@api_view(["GET"])
def save_exercise_db(request):
    """Start a dump of exercises and their world, tool and driver links.

    The dump goes to RoboticsAcademy/database/exercises/db.sql. The response
    confirms that the process started. It does not wait for the dump to finish.
    """
    subprocess.Popen(
        [
            """PGPASSWORD="robotics-academy-dev" pg_dump -U user-dev -d academy_db -h world_db --table public.exercises --table public.exercises_worlds --table public.exercises_tools --table public.exercises_drivers > RoboticsAcademy/database/exercises/db.sql""",
        ],
        shell=True,
        stdout=sys.stdout,
        stderr=subprocess.STDOUT,
        bufsize=1024,
        universal_newlines=True,
    )
    return Response({"success": True})


@csrf_exempt
@api_view(["GET"])
def save_world_db(request):
    """Start a background dump of the world configuration to /worlds.sql.

    The dump includes scenes, robots, tools, drivers and the tables that
    link them. The request returns before the dump finishes.
    """
    subprocess.Popen(
        [
            """PGPASSWORD="robotics-academy-dev" pg_dump -U user-dev -d academy_db -h world_db --table public.worlds --table public.worlds_robots --table public.scenes --table public.robots --table public.tools --table public.drivers --table public.worlds_supported_drivers --table public.scenes_supported_tools > /worlds.sql""",
        ],
        shell=True,
        stdout=sys.stdout,
        stderr=subprocess.STDOUT,
        bufsize=1024,
        universal_newlines=True,
    )
    return Response({"success": True})


active_project = None


@error_wrapper("GET", ["project_id"])
def enter_exercise(fal, request):
    """Open the exercise selected by project_id and return its editor settings.

    Only one project can be active in this server process. On first use,
    create its directory and academy.py, plus academy.cpp for exercises
    tagged MULTILANGUAGE. The tools list also includes the driver names.
    """
    project_id = request.GET.get("project_id")
    project = Exercise.objects.prefetch_related("tools").get(exercise_id=project_id)

    tools = list(project.tools.values_list("name", flat=True))
    drivers = list(project.drivers.values_list("name", flat=True))

    try:
        parsed_tags = ast.literal_eval(project.tags) if project.tags else []
    except (ValueError, SyntaxError):
        parsed_tags = []

    try:
        parsed_entrypoints = (
            ast.literal_eval(project.entrypoints) if project.entrypoints else []
        )
    except (ValueError, SyntaxError):
        parsed_entrypoints = []

    info = {
        "name": project.name,
        "tags": parsed_tags,
        "entrypoints": parsed_entrypoints,
        "tools": tools + drivers,
        "url": project.url,
    }

    global active_project
    if active_project is None:
        active_project = project_id
    else:
        raise Exception("Alredy open session")

    # Create filesystem base
    path = fal.exercise_path(project_id)
    if fal.exists(path) < 0:
        fal.mkdir(path)
        # Create base files
        file_path = fal.path_join(path, "academy.py")
        fal.create(file_path, "")
        for tag in parsed_tags:
            if tag == "MULTILANGUAGE":
                file_path = fal.path_join(path, "academy.cpp")
                fal.create(file_path, "")

    return JsonResponse({"success": True, "info": info})


@error_wrapper("POST")
def exit_exercise(fal, request):
    """Clear the active project so another exercise can open in this process."""
    print("Exit exercise")

    global active_project
    active_project = None

    return JsonResponse({"success": True})


@error_wrapper("GET")
def get_exercise_list(fal, request):
    """Return every exercise with its stored tags and status for the catalog."""
    project_list = []
    projects = Exercise.objects.all()

    for p in projects:
        project_list.append(
            {
                "exercise_id": p.exercise_id,
                "name": p.name,
                "description": p.description,
                "tags": p.tags,
                "status": p.status,
            }
        )

    return JsonResponse({"success": True, "exercises": project_list})


@error_wrapper("GET", ["project", "language"])
def get_helper_file_list(fal, request):
    """List the helper files for a project and language.

    The file_list field holds a JSON string encoding the directory tree.
    """
    project = request.GET.get("project")
    language = request.GET.get("language")

    path = fal.exercise_helper_path(project, language)
    file_list = fal.list_formatted(path, "Code")

    return Response({"file_list": EntryEncoder().encode(file_list)})


@error_wrapper("GET", ["project", "language", "filename"])
def get_helper_file(fal, request):
    """Read filename from the helper directory for the given project and language.

    Omit the binary query parameter for text. Supplying it returns the
    file bytes as a base64 string in the content field.
    """
    project = request.GET.get("project")
    language = request.GET.get("language")
    filename = request.GET.get("filename", None)
    binary = request.GET.get("binary", None)

    path = fal.exercise_helper_path(project, language)
    file_path = fal.path_join(path, filename)

    if binary is None or binary is False:
        content = fal.read(file_path)
    else:
        content = fal.read_binary(file_path)
        b64 = base64.b64encode(content)
        content = b64.decode("utf-8")

    serializer = FileContentSerializer({"content": content})
    return Response(serializer.data)


@error_wrapper("GET", ["project"])
def get_file_list(fal, request):
    """Return the file tree for the requested project as a JSON string.

    If listing the project directory fails, file_list contains an encoded
    empty list so the explorer can still open.
    """
    project_id = request.GET.get("project")
    project = Exercise.objects.get(exercise_id=project_id)
    user = request.GET.get("user", None)

    base_group = "Code"

    path = fal.exercise_path(project.exercise_id)

    try:
        file_list = fal.list_formatted(path, base_group)
    except Exception:
        return Response({"file_list": EntryEncoder().encode([])})

    return Response({"file_list": EntryEncoder().encode(file_list)})


@error_wrapper("POST", ["project_id", ("location", -1), "file_name"])
def create_file(fal, request):
    """Create a file in a project, optionally with starter code.

    Pass project_id, file_name and location. An empty location selects the
    project root. An omitted or unknown template leaves the file empty.

    A 412 response warns that the new file shadows a helper. The project
    file has already been created when this warning is returned.
    """
    project_id = request.data.get("project_id")
    location = request.data.get("location")
    filename = request.data.get("file_name")
    template = request.data.get("template", None)

    path = fal.exercise_path(project_id)
    create_path = fal.path_join(location, filename)
    file_path = fal.path_join(path, create_path)

    content = ""

    if template is not None:
        content = select_template(template)

    fal.create(file_path, content)

    if exists_in_helpers(fal, create_path, project_id):
        raise ResourceAlreadyExistsHelpers(create_path)

    return Response({"success": True})


@error_wrapper("POST", ["project_id", ("location", -1), "folder_name"])
def create_folder(fal, request):
    """Create folder_name at location inside project_id.

    An empty location selects the project root. A matching helper directory
    causes a 412 response before the directory is created.
    """
    project_id = request.data.get("project_id")
    location = request.data.get("location")
    folder_name = request.data.get("folder_name")

    path = fal.exercise_path(project_id)
    create_path = fal.path_join(location, folder_name)
    folder_path = fal.path_join(path, create_path)

    if exists_in_helpers(fal, create_path, project_id, folder=True):
        raise ResourceAlreadyExistsHelpers(create_path)

    fal.mkdir(folder_path)
    return Response({"success": True})


@error_wrapper("POST", ["project_id", "path", "rename_to"])
def rename_file(fal, request):
    """Move a file from path to rename_to within project_id.

    A destination that matches a helper file returns 412 before the move.
    """
    project_id = request.data.get("project_id")
    path = request.data.get("path")
    rename_path = request.data.get("rename_to")

    base_path = fal.exercise_path(project_id)

    if rename_path.startswith("/"):
        rename_path = rename_path[1:]

    file_path = fal.path_join(base_path, path)
    new_path = fal.path_join(base_path, rename_path)

    if exists_in_helpers(fal, rename_path, project_id):
        raise ResourceAlreadyExistsHelpers(rename_path)

    fal.renamefile(file_path, new_path)
    return JsonResponse({"success": True})


@error_wrapper("POST", ["project_id", "path", "rename_to"])
def rename_folder(fal, request):
    """Move a folder from path to rename_to within project_id.

    A destination that matches a helper folder returns 412 before the move.
    """
    project_id = request.data.get("project_id")
    path = request.data.get("path")
    rename_path = request.data.get("rename_to")

    if rename_path.startswith("/"):
        rename_path = rename_path[1:]

    base_path = fal.exercise_path(project_id)

    file_path = fal.path_join(base_path, path)
    new_path = fal.path_join(base_path, rename_path)

    if exists_in_helpers(fal, rename_path, project_id, folder=True):
        raise ResourceAlreadyExistsHelpers(rename_path)

    fal.renamedir(file_path, new_path)
    return JsonResponse({"success": True})


@error_wrapper("POST", ["project_id", "path"])
def delete_file(fal, request):
    """Delete the file at path relative to the root of project_id."""
    project_id = request.data.get("project_id")
    path = request.data.get("path")

    base_path = fal.exercise_path(project_id)

    file_path = fal.path_join(base_path, path)

    fal.removefile(file_path)
    return JsonResponse({"success": True})


@error_wrapper("POST", ["project_id", "path"])
def delete_folder(fal, request):
    """Delete the folder at path and all its contents within project_id."""
    project_id = request.data.get("project_id")
    path = request.data.get("path")

    base_path = fal.exercise_path(project_id)

    file_path = fal.path_join(base_path, path)

    fal.removedir(file_path)
    return JsonResponse({"success": True})


@error_wrapper("GET", ["project", "filename"])
def get_file(fal, request):
    """Read filename relative to the directory identified by project.

    Omit the binary query parameter for text. If present, even as the
    string "false", it selects base64-encoded content.
    """
    project_id = request.GET.get("project", None)
    filename = request.GET.get("filename", None)
    user = request.GET.get("user", None)

    binary = request.GET.get("binary", None)

    path = fal.exercise_path(project_id)

    file_path = fal.path_join(path, filename)

    if binary is None or binary is False:
        content = fal.read(file_path)
    else:
        content = fal.read_binary(file_path)
        b64 = base64.b64encode(content)
        content = b64.decode("utf-8")

    serializer = FileContentSerializer({"content": content})
    return Response(serializer.data)


@error_wrapper("POST", ["project", "filename", ("content", -1)])
def save_file(fal, request):
    """Replace the text in an existing project file.

    Pass project, filename and content. An empty content string clears
    the file.
    """
    project_id = request.data.get("project")
    filename = request.data.get("filename")
    content = request.data.get("content")

    path = fal.exercise_path(project_id)

    file_path = fal.path_join(path, filename)

    fal.write(file_path, content)
    return Response({"success": True})


@error_wrapper("GET", ["project"])
def get_worlds_list(fal, request):
    """List world names for the project, putting default worlds first."""
    project_id = request.GET.get("project")
    project = Exercise.objects.get(exercise_id=project_id)

    worlds_list = []

    proj_worlds = project.worlds.all()
    proj_worlds = sorted(
        proj_worlds,
        key=lambda world: not ExerciseWorlds.objects.get(
            exercise=project, world=world
        ).is_default,
    )

    for world in proj_worlds:
        worlds_list.append(world.name)

    return Response({"worlds_list": worlds_list})


def get_used_elements(supported, used):
    """Return the requested tool or driver names supported by the world.

    The supported objects expose a name attribute. The used list contains
    names. The result removes duplicates and has no guaranteed order.
    """
    supported_list = []
    for s in supported:
        supported_list.append(s.name)
    set1 = set(supported_list)
    set2 = set(used)
    # Find intersection of the sets (common elements)
    common_elements = set1.intersection(set2)
    return list(common_elements)


@error_wrapper("GET", ["project"])
def get_docker_world_data(fal, request):
    """Build the launch settings for a project and its selected world.

    For a project with worlds, pass the world name in the query. The response
    includes one robot entry per starting pose and only the supported tools
    and drivers. Scene settings override the matching tool defaults.

    For a project without worlds, the scene fields are null, the robot list
    is empty and the project keeps its own tool settings.
    """
    name = request.GET.get("world")
    project_id = request.GET.get("project")
    project = Exercise.objects.prefetch_related("tools", "drivers", "worlds").get(
        exercise_id=project_id
    )

    robots = []
    robots_config = []
    tools = []
    drivers = []
    tools_configuration = {}

    for tool_name, base_config in project.tools.values_list("name", "base_config"):
        tools.append(tool_name)
        if base_config is not None and base_config != str(None):
            tools_configuration[tool_name] = base_config

    for driver_name, base_config in project.drivers.values_list("name", "base_config"):
        drivers.append(driver_name)
        # if base_config is not None and base_config != str(None):
        #     tools_configuration[driver_name] = base_config

    if not project.worlds.exists():
        config = {
            "name": None,
            "scene": {
                "name": None,
                "launch_file_path": None,
                "ros_version": None,
                "type": None,
                "tools_config": None,
            },
            "robot": robots,
            "tools": tools,
            "tools_config": tools_configuration,
        }
        return Response({"success": True, "world": config})

    world = World.objects.get(name=name)

    ros_version = world.scene.ros_version
    world_type = world.scene.type

    supported_tools = world.scene.tools_supported.all()
    supported_drivers = world.drivers_supported.all()
    supported_tools_config = {}

    tools = get_used_elements(supported_tools, tools)
    drivers = get_used_elements(supported_drivers, drivers)

    for supported_tool in supported_tools:
        config = SceneSupportedTools.objects.get(
            scene=world.scene, tool=supported_tool
        ).config
        if config is not None and config != str(None):
            supported_tools_config[supported_tool.name] = config

    for tool in tools:
        if tool in supported_tools_config:
            tools_configuration[tool] = supported_tools_config[tool]

    robot_models = world.robots.all()
    for robot in robot_models:
        for pose in WorldRobots.objects.get(world=world, robot=robot).poses:
            robot_config = {
                "name": robot.name,
                "launch_file_path": robot.launch_file_path,
                "ros_version": ros_version,
                "type": world_type,
                "start_pose": pose,
                "entity": robot.entity,
                "extra_config": robot.extra_config,
            }
            robots_config.append(robot_config.copy())

    config = {
        "name": world.name,
        "scene": {
            "name": world.scene.name,
            "launch_file_path": world.scene.launch_file_path,
            "ros_version": ros_version,
            "type": world_type,
            "tools_config": tools_configuration,
        },
        "robot": robots_config,
        "tools": tools,
        "drivers": drivers,
        "tools_config": tools_configuration,
    }

    print(config)
    # raise Exception("AAAA")

    return Response({"success": True, "world": config})


@error_wrapper("POST", ["project_id", "file_name", ("location", -1), "content"])
def upload(fal, request):
    """Create a binary file from base64-encoded content.

    The request supplies project_id, file_name, location and content.
    An empty location selects the project root. A helper with the same
    path blocks the upload before any bytes are written.
    """
    # Get the name and the zip file from the request
    project_id = request.data.get("project_id")
    file_name = request.data.get("file_name")
    location = request.data.get("location")
    content = request.data.get("content")

    path = fal.exercise_path(project_id)
    create_path = fal.path_join(location, file_name)
    file_path = fal.path_join(path, create_path)

    if exists_in_helpers(fal, create_path, project_id):
        raise ResourceAlreadyExistsHelpers(create_path)

    fal.create_binary(file_path, base64.b64decode(content))
    return Response({"success": True})
