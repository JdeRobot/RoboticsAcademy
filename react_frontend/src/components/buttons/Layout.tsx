import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import SpaceDashboardRoundedIcon from "@mui/icons-material/SpaceDashboardRounded";
import React from "react";
import { useIDE } from "jderobot-ide-interface";
import { Dropdown } from "./Dropdown";

/** Switch between the editor, the viewers and the combined layout. */
const LayoutButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  return (
    <Dropdown
      id="layout"
      title="Layout"
      width={120}
      setter={IDE.layout.set}
      possibleValues={["only-editor", "only-viewers", "both"]}
    >
      <SpaceDashboardRoundedIcon htmlColor={theme.palette.text} />
    </Dropdown>
  );
};

export default LayoutButton;
