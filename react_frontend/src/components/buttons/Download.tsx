import React from "react";
import FileDownloadRoundedIcon from "@mui/icons-material/FileDownloadRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { useIDE } from "jderobot-ide-interface";
import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";

/** Ask the IDE to download the current project code. */
const DownloadButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <StyledHeaderButton
      bgColor={theme.palette.primary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="download-code"
      onClick={() => IDE.download()}
      title="Download code"
    >
      <FileDownloadRoundedIcon htmlColor={theme.palette.text} />
    </StyledHeaderButton>
  );
};

export default DownloadButton;
