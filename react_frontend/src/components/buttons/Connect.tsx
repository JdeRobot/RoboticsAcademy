import React from "react";
import { StyledHeaderConnectButton } from "Styles/headers/HeaderMenu.styles";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { useIDE } from "jderobot-ide-interface";

/** Start a backend connection and disable the button while the IDE loads. */
const ConnectButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <StyledHeaderConnectButton
      color={theme.palette.text}
      bgColor={theme.palette.secondary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="connect-with-rb"
      onClick={IDE.connect}
      title="Connect to the Robotics Backend"
      disabled={IDE.loading}
    >
      {IDE.loading ? "Connecting ..." : "Click to connect"}
    </StyledHeaderConnectButton>
  );
};

export default ConnectButton;
