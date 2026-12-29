import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import HomeRoundedIcon from "@mui/icons-material/HomeRounded";
import { Link } from "react-router";
import React from "react";

const HomeButton = () => {
  const theme = useAcademyTheme();

  return (
    <StyledHeaderButton
      as={Link}
      to=".."
      viewTransition
      bgColor={theme.palette.primary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="return-academy"
      title="Return to Academy"
    >
      <HomeRoundedIcon htmlColor={theme.palette.text} />
    </StyledHeaderButton>
  );
};

export default HomeButton;
