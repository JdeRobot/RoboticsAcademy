/* eslint-disable react/react-in-jsx-scope */
import { type ReactNode } from "react";

import {
  getFile,
  getFileList,
  getHelperFileList,
  getRoboticsBackendWorld,
  listWorlds,
  saveFile,
} from "Api";
import { ExerciseHeader } from "Components/headers";
import Frequencies from "Components/statusBar/Frequencies";
import { getHalGuiMethods } from "Helpers/editor";
import { fileExplorer } from "Helpers/explorer";
import { zipCodeFiles, zipHelperFiles } from "Helpers/utils";
import IdeInterface, {
  Entry,
  ExtraApi,
  ExtraSnippets,
  IdeProvider,
  StatusBarComponents,
  useError,
} from "jderobot-ide-interface";
import JSZip from "jszip";
import { StyledExerciseContainer } from "Styles/layouts/ExerciseContainer.styles";
import commons from "../../common.zip";

import { SSHConsole, VncViewer } from "jderobot-ide-interface";

import CameraAltRoundedIcon from "@mui/icons-material/CameraAltRounded";
import ImportantDevicesRoundedIcon from "@mui/icons-material/ImportantDevicesRounded";
import OndemandVideoRoundedIcon from "@mui/icons-material/OndemandVideoRounded";
import PrecisionManufacturingRoundedIcon from "@mui/icons-material/PrecisionManufacturingRounded";
import TerminalRoundedIcon from "@mui/icons-material/TerminalRounded";
import VideoCameraBackRoundedIcon from "@mui/icons-material/VideoCameraBackRounded";
import Camera from "Components/visualizers/Camera";
import Video from "Components/visualizers/Video";

const base_file = {
  name: `academy.py`,
  is_dir: false,
  path: `academy.py`,
  group: "code",
  access: true,
  files: [],
};

/**
 * Connect the studio IDE to project files, world settings, the editor and the
 * available viewers.
 */
const ExerciseContainer = ({
  project,
  name,
  multiLanguage,
  url,
  additionalEntrypoints,
  children,
}: {
  project: string;
  name: string;
  url?: string;
  multiLanguage: boolean;
  additionalEntrypoints: string[];
  children: ReactNode;
}) => {
  const { warning } = useError();

  async function loadFiles(files: Entry[], user?: string) {
    const zip = new JSZip();
    await zipCodeFiles(zip, files, project, user);
    return zip;
  }

  /** Build the run archive from the saved project tree. */
  const getUserZip = async (id: string, entrypoint: Entry, user?: string) => {
    const files = await getFileList(id, user);
    const jsonFiles = JSON.parse(files);
    const zip = await loadFiles(jsonFiles, user);
    return zip;
  };

  /**
   * Package the language helpers separately. Python entry points also need the
   * shared interfaces from common.zip.
   */
  const getExtraZip = async (
    id: string,
    entrypoint: Entry,
    language?: string,
  ) => {
    const helperZip = new JSZip();

    const extension = entrypoint.path.split(".").pop();

    if (extension === "py") {
      await helperZip.loadAsync(commons);
    }

    const helper_files = await getHelperFileList(id, language ?? "python");

    await zipHelperFiles(
      helperZip,
      helper_files,
      id,
      language ?? "python",
      entrypoint,
    );

    return helperZip;
  };

  const editorApi: ExtraApi = {
    file: {
      get: (project: string, file: Entry, user?: string) => {
        //TODO: allow binary support
        return getFile(project, file.path, user);
      },
      save: (project: string, file: Entry, content: string, user?: string) => {
        return saveFile(project, file.path, content, user);
      },
    },
  };

  const statusBar: StatusBarComponents = {
    extras: [<Frequencies key="freq-statusBar" />],
  };

  const extraSnippets: ExtraSnippets = {
    triggers: ["WebGUI", "HAL", "Frequencies"],
    loader: (prevWord: string) => {
      return getHalGuiMethods(prevWord);
    },
  };

  /**
   * Adapt the launch settings for the IDE, which also includes the selected
   * tools in its driver list.
   */
  const getWorldConfig = async (id: string, world: string) => {
    const worldConfig = await getRoboticsBackendWorld(id, world);

    const tools = worldConfig.tools;
    const drivers = worldConfig.drivers.concat(tools);
    const scene_config = worldConfig.scene;
    const robot_config = worldConfig.robot;

    return {
      world: {
        name: world,
        scene: scene_config,
        robot: robot_config,
      },
      tools: tools,
      tools_config: worldConfig.tools_config,
      drivers: drivers,
    };
  };

  const supportedTools = [
    {
      component: children,
      icon: <ImportantDevicesRoundedIcon />,
      name: "Web Gui",
      id: "web_gui",
      group: "debug-interface",
      active: true,
      order: 1,
    },
    {
      component: <Camera />,
      icon: <CameraAltRoundedIcon />,
      name: "WebCam",
      id: "webcam",
      group: "video-input",
      active: true,
      order: 3,
    },
    {
      component: <Video />,
      icon: <OndemandVideoRoundedIcon />,
      name: "Local video",
      id: "video",
      group: "video-input",
      active: true,
      order: 3,
    },
    {
      component: (
        <VncViewer
          route={"sim"}
          message={"Click Play to connect to the Robotics Backend"}
        />
      ),
      icon: <VideoCameraBackRoundedIcon />,
      name: "Gazebo",
      id: "simulator",
      active: true,
      order: 98,
    },
    {
      component: (
        <VncViewer
          route={"rviz"}
          message={"Click Play to connect to the Robotics Backend"}
        />
      ),
      icon: <PrecisionManufacturingRoundedIcon />,
      name: "Rviz",
      id: "rviz",
      active: true,
      order: 10,
    },
    {
      component: <SSHConsole />,
      icon: <TerminalRoundedIcon />,
      name: "Terminal",
      id: "console",
      active: true,
      order: 99,
    },
  ];

  return (
    <StyledExerciseContainer>
      <IdeProvider
        id={project}
        name={name}
        supportedLangEntrypoints={
          multiLanguage ? ["python", "cpp"] : ["python"]
        }
        extraEntrypoints={additionalEntrypoints}
        supportedTools={supportedTools}
        listWorlds={listWorlds}
        setManagerAddress={async () => {}}
        getUserZip={getUserZip}
        getExtraZip={getExtraZip}
        getWorldConfig={getWorldConfig}
      >
        <ExerciseHeader url={url} />
        <IdeInterface
          api={editorApi}
          options={[]}
          statusBarComponents={statusBar}
          explorers={[fileExplorer(warning)]}
          extraEditors={[]}
          baseFile={base_file}
          extraSnippets={extraSnippets}
        />
      </IdeProvider>
    </StyledExerciseContainer>
  );
};

export default ExerciseContainer;
