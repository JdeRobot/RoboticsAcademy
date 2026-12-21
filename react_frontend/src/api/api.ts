import axios, { AxiosError } from "axios";
import { Entry } from "jderobot-ide-interface";
import { type Exercise, type ExerciseData } from "Types/exercises";

/** Read a cookie by name, returning undefined if there is no unique match. */
const getCookie = (name: string) => {
  const value = `; ${document.cookie}`;
  const parts = value.split(`; ${name}=`);
  if (parts.length === 2) return parts.pop()?.split(";").shift();
  return undefined;
};

/** Set the Django CSRF header for requests that change project data. */
const axiosExtra = () => ({
  headers: {
    "X-CSRFToken": getCookie("csrftoken"),
  },
});

type ApiError = AxiosError<Record<string, string>, Record<string, unknown>>;

/**
 * Open a project session and add its ID to the editor settings. Load the world
 * list separately with listWorlds.
 */
const getProjectData = async (
  projectId?: string,
): Promise<Omit<ExerciseData, "worlds">> => {
  if (!projectId) throw new Error("Current Project ID is not set");

  const apiUrl = `/academy/enter_exercise/?project_id=${projectId}`;

  try {
    const response = await axios.get(apiUrl);
    const data = response.data.info;
    data["exercise_id"] = projectId;

    return data;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Start a keepalive request to release the session when the page closes. The
 * returned promise resolves without waiting for the server.
 */
const exitProject = async () => {
  const apiUrl = `/academy/exit_exercise/`;

  // Define headers for source validation
  const headers = new Headers();
  headers.append("Content-Type", "application/json");
  headers.append("X-CSRFToken", getCookie("csrftoken")!);

  // Send with keepalive to persist across page unload
  fetch(apiUrl, {
    method: "POST",
    headers: headers,
    keepalive: true, // Critical for reliability during unload
  }).catch((error) => console.error("Beacon failed:", error));

  // try {
  //   const data = new FormData();
  //   const csfr = getCookie("csrftoken");
  //   if (csfr !== undefined) {
  //     data.append("csrfmiddlewaretoken", csfr);
  //     navigator.sendBeacon(apiUrl, data);
  //   }
  // } catch (e: unknown) {
  //   const error = e as ApiError;
  //   throw Error(error.response?.data.message, { cause: e });
  // }
};

/** Fetch the catalog, including inactive exercises and prototypes. */
const getExerciseList = async (): Promise<Exercise[]> => {
  const apiUrl = `/academy/get_exercise_list/`;

  try {
    const response = await axios.get(apiUrl);
    return response.data.exercises;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Return the available world names with the defaults first. */
const listWorlds = async (project: string) => {
  if (!project) throw new Error("Current Project id is not set");

  const apiUrl = `/academy/get_worlds_list?project=${encodeURIComponent(
    project,
  )}`;

  try {
    const response = await axios.get(apiUrl);
    return response.data.worlds_list;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Fetch the scene, robot instances, drivers and tool settings used to launch
 * the selected world. Projects without worlds may omit drivers.
 */
const getRoboticsBackendWorld = async (project: string, world: string) => {
  if (!project) throw new Error("Current Project id is not set");

  const apiUrl = `/academy/get_docker_world_data?world=${encodeURIComponent(
    world,
  )}&project=${encodeURIComponent(project)}`;

  try {
    const response = await axios.get(apiUrl);
    return {
      scene: response.data.world.scene,
      robot: response.data.world.robot,
      drivers: response.data.world.drivers,
      tools: response.data.world.tools,
      tools_config: response.data.world.tools_config,
    };
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Read a file from the selected language template. In binary mode, decode the
 * base64 response into a binary string.
 */
const getHelperFile = async (
  project: string,
  language: string,
  fileName: string,
  binary?: boolean,
) => {
  if (!project) throw new Error("Current Project id is not set");
  if (!language) throw new Error("Current Language is not set");
  if (!fileName) throw new Error("File name is not set");

  let apiUrl = `/academy/get_helper_file?project=${encodeURIComponent(
    project,
  )}&language=${encodeURIComponent(language)}&filename=${encodeURIComponent(
    fileName,
  )}`;

  if (binary) apiUrl += `&binary=true`;

  try {
    const response = await axios.get(apiUrl);
    if (binary) {
      return atob(response.data.content);
    }
    return response.data.content;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Parse the helper file tree for one language into explorer entries. */
const getHelperFileList = async (
  project: string,
  language: string,
): Promise<Entry[]> => {
  if (!project) throw new Error("Current Project id is not set");
  if (!language) throw new Error("Current Language is not set");

  const apiUrl = `/academy/get_helper_file_list?project=${encodeURIComponent(
    project,
  )}&language=${encodeURIComponent(language)}`;

  try {
    const response = await axios.get(apiUrl);
    return JSON.parse(response.data.file_list);
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Return the project tree as a JSON string. Call JSON.parse before walking the
 * entries.
 */
const getFileList = async (project: string, user?: string) => {
  if (!project) throw new Error("Current Project id is not set");

  // TODO:add whitelist parameter

  let apiUrl = `/academy/get_file_list?project=${encodeURIComponent(project)}`;

  if (user !== undefined) apiUrl += `&user=${encodeURIComponent(user)}`;

  try {
    const response = await axios.get(apiUrl);
    return response.data.file_list;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Read a project-relative path as text or, in binary mode, a binary string
 * decoded with atob.
 */
const getFile = async (
  project: string,
  fileName: string,
  user?: string,
  binary?: boolean,
) => {
  if (!project) throw new Error("Project name is not set");
  if (!fileName) throw new Error("File name is not set");

  let apiUrl = `/academy/get_file?project=${encodeURIComponent(
    project,
  )}&filename=${encodeURIComponent(fileName)}`;

  if (user !== undefined) apiUrl += `&user=${encodeURIComponent(user)}`;
  if (binary) apiUrl += `&binary=true`;

  try {
    const response = await axios.get(apiUrl);
    if (binary) {
      return atob(response.data.content);
    }
    return response.data.content;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Replace the text of an existing file. An empty string clears the file. */
const saveFile = async (
  project: string,
  fileName: string,
  content: string,
  user?: string,
) => {
  if (!project) throw new Error("Current Project name is not set");
  if (!fileName) throw new Error("Current File name is not set");

  const apiUrl = "/academy/save_file/";

  const params: { [key: string]: string } = {
    project: project,
    content: content,
    filename: fileName,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Create a file with optional starter code. Pass an empty location for the
 * project root.
 *
 * If the file shadows a helper, the server returns 412 after creating it. The
 * optional warning callback runs before the promise rejects.
 */
const createFile = async (
  projectId: string,
  fileName: string,
  location: string,
  template?: string,
  warning?: (msg: string) => void,
  user?: string,
) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!fileName) throw new Error("File name is not set");
  if (location === undefined) throw new Error("Location is not set");

  const apiUrl = "/academy/create_file/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    location: location,
    file_name: fileName,
  };

  if (template !== undefined) params["template"] = template;
  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;

    if (warning !== undefined && error.response?.status === 412) {
      warning(`You are overwriting a helper file with the name of ${fileName}

      Bear this in mind as it may result in unexpected behavior
      `);
    }

    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Move a file between project-relative paths, including the file name in both
 * paths.
 */
const renameFile = async (
  projectId: string,
  path: string,
  new_path: string,
  user?: string,
) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!path) throw new Error("Path is not set");
  if (!new_path) throw new Error("New path is not set");

  const apiUrl = "/academy/rename_file/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    path: path,
    rename_to: new_path,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Delete a single file by its path relative to the project root. */
const deleteFile = async (projectId: string, path: string, user?: string) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!path) throw new Error("Path is not set");

  const apiUrl = "/academy/delete_file/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    path: path,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Create a file from nonempty base64 content. Pass an empty location to upload
 * to the project root.
 */
const uploadFile = async (
  projectId: string,
  fileName: string,
  location: string,
  content: string,
  user?: string,
) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!fileName) throw new Error("File name is not set");
  if (location === undefined) throw new Error("Location is not set");
  if (!content) throw new Error("Content is not defined");

  const apiUrl = "/academy/upload/";
  const params: { [key: string]: string } = {
    project_id: projectId,
    file_name: fileName,
    location: location,
    content: content,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Create a folder under location. A matching helper folder blocks creation. */
const createFolder = async (
  projectId: string,
  location: string,
  folderName: string,
  user?: string,
) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!folderName) throw new Error("Folder name is not set");
  if (location === undefined) throw new Error("Location is not set");

  const apiUrl = "/academy/create_folder/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    location: location,
    folder_name: folderName,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/**
 * Report an execution event and log request failures without interrupting the
 * run.
 */
const sendExecutionProbe = async (project: string, eventType: string) => {
  const apiUrl = "/academy/register_execution_probe/";
  const params = {
    project_id: project,
    event: eventType,
  };

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    console.error(e);
  }
};

/**
 * Report an editor event with an optional last edit timestamp. Request
 * failures only go to the console.
 */
const sendTypingProbe = async (
  project: string,
  eventType: string,
  lastEditTimestamp?: string,
) => {
  const apiUrl = "/academy/register_typing_probe/";
  const params = {
    project_id: project,
    event: eventType,
    last_edit_timestamp: lastEditTimestamp,
  };

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    console.error(e);
  }
};

/** Move a folder and its contents to a new path within the project. */
const renameFolder = async (
  projectId: string,
  path: string,
  new_path: string,
  user?: string,
) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!path) throw new Error("Path is not set");
  if (!new_path) throw new Error("New path is not set");

  const apiUrl = "/academy/rename_folder/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    path: path,
    rename_to: new_path,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

/** Delete the selected project folder and all its contents. */
const deleteFolder = async (projectId: string, path: string, user?: string) => {
  if (!projectId) throw new Error("Current Project name is not set");
  if (!path) throw new Error("Path is not set");

  const apiUrl = "/academy/delete_folder/";

  const params: { [key: string]: string } = {
    project_id: projectId,
    path: path,
  };

  if (user !== undefined) params["user"] = user;

  try {
    await axios.post(apiUrl, params, axiosExtra());
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

export {
  createFile,
  createFolder,
  deleteFile,
  deleteFolder,
  exitProject,
  getExerciseList,
  getFile,
  getFileList,
  getHelperFile,
  getHelperFileList,
  getProjectData,
  getRoboticsBackendWorld,
  listWorlds,
  renameFile,
  renameFolder,
  saveFile,
  sendExecutionProbe,
  sendTypingProbe,
  uploadFile,
};
