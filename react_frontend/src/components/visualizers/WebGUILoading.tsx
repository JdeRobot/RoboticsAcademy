import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { StyledWebGUIError } from "Styles/visualizers/WebGUIPreview.styles";
import WebGUIContainer from "Components/exercise/WebGUIContainer";
import React from "react";

/** Show the loading state while React imports the exercise WebGUI. */
const WebGUILoading = () => {
  const theme = useAcademyTheme();

  return (
    <WebGUIContainer>
      <StyledWebGUIError color={theme.palette.primary}>
        <h3>Loading ...</h3>
      </StyledWebGUIError>
    </WebGUIContainer>
  );
};

export default WebGUILoading;
