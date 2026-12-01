import AppBar from "@mui/material/AppBar";
import Toolbar from "@mui/material/Toolbar";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { LogoIcon } from "Icons/index";
import { RefObject, useEffect, useRef, useState } from "react";
import { Link } from "react-router";
import {
  StyledHeaderButtonContainer,
  StyledHeaderText,
  StyledProject,
} from "../../styles/headers/HeaderMenu.styles";

import {
  ConnectButton,
  DownloadButton,
  ForumButton,
  HomeButton,
  InfoButton,
  LayoutButton,
  PlayPauseButton,
  ResetButton,
  TerminateUniverseButton,
  ThemeButton,
  TheoryButton,
  ToolButton,
  WorldButton,
} from "Components/buttons";
import { subscribe, unsubscribe } from "Helpers/utils";
import { CommsManager } from "jderobot-commsmanager";
import { Entry, Layout, type ViewersEntry } from "jderobot-ide-interface";
const ExerciseHeader = ({
  project,
  name,
  supportedLanguages,
  url,
  setLayout,
  connectManager,
  commsManager,
  userRef,
  additionalEntrypoints,
  tools,
  setTools,
  baseWorld
}: {
  project: string;
  name: string;
  supportedLanguages: string[];
  url?: string;
  setLayout: (layout: Layout) => void;
  commsManager: CommsManager | null;
  userRef: RefObject<string | undefined>;
  connectManager: (
    desiredState?: string,
    callback?: () => void,
  ) => Promise<void>;
  additionalEntrypoints: string[];
  tools: ViewersEntry[];
  setTools: (tools: string[]) => void;
  baseWorld?: string;
}) => {
  const theme = useAcademyTheme();

  return (
    <AppBar position="static">
      <Toolbar
        style={{
          backgroundColor: theme.palette.primary,
          height: "50px",
          minHeight: "50px",
        }}
      >
        <Link to=".." viewTransition>
          <LogoIcon
            style={{ width: "40px", height: "40px", marginRight: "10px" }}
          />
        </Link>
        <StyledHeaderText color={theme.palette.text}>
          Robotics Academy by JdeRobot
        </StyledHeaderText>

        <StyledProject color={theme.palette.text}>
          <div>{name}</div>
        </StyledProject>
        <StyledHeaderButtonContainer>
          <HomeButton />
          <ThemeButton />
          <DownloadButton project={project} />
          <LayoutButton setLayout={setLayout} />
          <ExecutionControl
            project={project}
            supportedLanguages={supportedLanguages}
            commsManager={commsManager}
            connectManager={connectManager}
            userRef={userRef}
            additionalEntrypoints={additionalEntrypoints}
            baseWorld={baseWorld}
            tools={tools}
            setTools={setTools}
          />
          <TheoryButton url={url} />
          <InfoButton />
          <ForumButton />
        </StyledHeaderButtonContainer>
      </Toolbar>
    </AppBar>
  );
};

const ExecutionControl = ({
  project,
  supportedLanguages,
  commsManager,
  connectManager,
  userRef,
  additionalEntrypoints,
  tools,
  setTools,
  baseWorld
}: {
  project: string;
  supportedLanguages: string[];
  commsManager: CommsManager | null;
  userRef: RefObject<string | undefined>;
  connectManager: (
    desiredState?: string,
    callback?: () => void,
  ) => Promise<void>;
  additionalEntrypoints: string[];
  tools: ViewersEntry[];
  setTools: (tools: string[]) => void;
  baseWorld?: string;
}) => {
  const [state, setState] = useState<string | undefined>(
    commsManager?.getState(),
  );
  const entrypointRef = useRef<Entry | undefined>(undefined);

  const updateState = (e: unknown) => {
    const T = CustomEvent<{ detail: unknown }>;
    if (e instanceof T) {
      setState(e.detail.state);
    }
  };

  const updateCurrent = (e: unknown) => {
    const T = CustomEvent<{ detail: { file?: Entry } }>;
    if (e instanceof T) {
      entrypointRef.current = e.detail.file;
    }
  };

  useEffect(() => {
    subscribe("CommsManagerStateChange", updateState);
    subscribe("currentFile", updateCurrent);

    return () => {
      unsubscribe("CommsManagerStateChange", updateState);
      unsubscribe("currentFile", updateCurrent);
    };
  }, []);

  const viewConnect = state === undefined || state === "idle";

  return (
    <>
      {viewConnect ? (
        <ConnectButton connectManager={connectManager} />
      ) : (
        <>
          <WorldButton project={project} commsManager={commsManager} baseWorld={baseWorld} setTools={setTools}/>
          <ToolButton tools={tools} />
          <PlayPauseButton
            project={project}
            supportedLanguages={supportedLanguages}
            userRef={userRef}
            entrypointRef={entrypointRef}
            additionalEntrypoints={additionalEntrypoints}
          />
          <ResetButton project={project} />
          <TerminateUniverseButton project={project} />
        </>
      )}
    </>
  );
};

export default ExerciseHeader;
