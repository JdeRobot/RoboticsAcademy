import axios, { AxiosError } from "axios";
import { Entry } from "jderobot-ide-interface";
import { type Exercise, type ExerciseData } from "Types/exercises";

const getCookie = (name: string) => {
  const value = `; ${document.cookie}`;
  const parts = value.split(`; ${name}=`); //to get CSRF token among all the cookies in 'value'
  if (parts.length === 2) return parts.pop()?.split(";").shift();
  return undefined;
};

const axiosExtra = () => ({
  headers: {
    "X-CSRFToken": getCookie("csrftoken"),
  },
});

type ApiError = AxiosError<Record<string, string>, Record<string, unknown>>;

const getProjectData = async (
  projectId?: string,
): Promise<Omit<ExerciseData, "worlds">> => {
  if (!projectId) throw new Error("Current Project ID is not set");

  const apiUrl = `/academy/enter_exercise/?project_id=${projectId}`;

  try {
    const response = await axios.get(apiUrl);
    const data = response.data.info;
    data["exercise_id"] = projectId;
    data["session"] = response.data.session;

    return data;
  } catch (e: unknown) {
    const error = e as ApiError;
    throw Error(error.response?.data.message, { cause: e });
  }
};

const exitProject = async (session: string) => {
  const apiUrl = `/academy/exit_exercise/`;

  // Define headers for source validation
  const headers = new Headers();
  headers.append("Content-Type", "application/json");
  headers.append("X-CSRFToken", getCookie("csrftoken")!);

  // Send with keepalive to persist across page unload
  fetch(apiUrl, {
    method: "POST",
    headers: headers,
    body: JSON.stringify({ session: session }),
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

// Tells the server this tab still has the exercise open
const sendHeartbeat = async (session: string) => {
  const apiUrl = "/academy/exercise_heartbeat/";

  try {
    await axios.post(apiUrl, { session: session }, axiosExtra());
  } catch (e: unknown) {
    console.error("Heartbeat failed:", (e as Error).message);
  }
};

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
  sendHeartbeat,
  sendTypingProbe,
  uploadFile,
};
