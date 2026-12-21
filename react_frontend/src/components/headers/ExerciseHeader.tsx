import React from "react";
import AppBar from "@mui/material/AppBar";
import Toolbar from "@mui/material/Toolbar";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { LogoIcon } from "Icons/index";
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
import { states } from "jderobot-commsmanager";
import { useIDE } from "jderobot-ide-interface";
/** Show project controls and an optional link to the exercise page. */
const ExerciseHeader = ({ url }: { url?: string }) => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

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
          <div>{IDE.name}</div>
        </StyledProject>
        <StyledHeaderButtonContainer>
          <HomeButton />
          <ThemeButton />
          <DownloadButton />
          <LayoutButton />
          <ExecutionControl />
          <TheoryButton url={url} />
          <InfoButton />
          <ForumButton />
        </StyledHeaderButtonContainer>
      </Toolbar>
    </AppBar>
  );
};

/** Show Connect while idle and the world, tool and run controls otherwise. */
const ExecutionControl = () => {
  const IDE = useIDE();

  return (
    <>
      {IDE.ram_state === states.IDLE ? (
        <ConnectButton />
      ) : (
        <>
          <WorldButton />
          <ToolButton />
          <PlayPauseButton />
          <ResetButton />
          <TerminateUniverseButton />
        </>
      )}
    </>
  );
};

export default ExerciseHeader;
