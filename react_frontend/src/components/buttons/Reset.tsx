/* eslint-disable react/react-in-jsx-scope */
import ReplayRoundedIcon from "@mui/icons-material/ReplayRounded";
import SyncRoundedIcon from "@mui/icons-material/SyncRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";
import { useIDE } from "jderobot-ide-interface";

/** Reset the application without selecting another world. */
const ResetButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <StyledHeaderButton
      bgColor={theme.palette.primary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="reset-app"
      onClick={() => IDE.execution.reset()}
      title="Reset app"
      disabled={IDE.loading}
    >
      {IDE.loading ? (
        <SyncRoundedIcon htmlColor={theme.palette.text} id="loading-spin" />
      ) : (
        <ReplayRoundedIcon htmlColor={theme.palette.text} />
      )}
    </StyledHeaderButton>
  );
};

export default ResetButton;
