import React from "react";
import PauseRoundedIcon from "@mui/icons-material/PauseRounded";
import PlayArrowRoundedIcon from "@mui/icons-material/PlayArrowRounded";
import SyncRoundedIcon from "@mui/icons-material/SyncRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { states } from "jderobot-commsmanager";
import { useIDE } from "jderobot-ide-interface";
import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";

/** Show Pause while the app is running and Run when it can start. */
const PlayPauseButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <>
      <StyledHeaderButton
        bgColor={theme.palette.primary}
        hoverColor={theme.palette.secondary}
        roundness={theme.roundness}
        id="run-app"
        onClick={() => IDE.execution.execute()}
        title="Run app"
        disabled={IDE.loading}
      >
        {IDE.loading ? (
          <SyncRoundedIcon htmlColor={theme.palette.text} id="loading-spin" />
        ) : (
          <>
            {IDE.ram_state === states.RUNNING ? (
              <PauseRoundedIcon htmlColor={theme.palette.text} />
            ) : (
              <PlayArrowRoundedIcon htmlColor={theme.palette.text} />
            )}
          </>
        )}
      </StyledHeaderButton>
    </>
  );
};

export default PlayPauseButton;
