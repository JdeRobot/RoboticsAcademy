import React from "react";
import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";
import { useIDE } from "jderobot-ide-interface";
import StopCircleRoundedIcon from "@mui/icons-material/StopCircleRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import SyncRoundedIcon from "@mui/icons-material/SyncRounded";

/** Stop the running world through the IDE execution manager. */
const TerminateUniverseButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <StyledHeaderButton
      bgColor={theme.palette.primary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="stop-world"
      onClick={() => IDE.execution.kill()}
      title="Stop World"
      disabled={IDE.loading}
    >
      {IDE.loading ? (
        <SyncRoundedIcon htmlColor={theme.palette.text} id="loading-spin" />
      ) : (
        <StopCircleRoundedIcon htmlColor={theme.palette.text} />
      )}
    </StyledHeaderButton>
  );
};

export default TerminateUniverseButton;
