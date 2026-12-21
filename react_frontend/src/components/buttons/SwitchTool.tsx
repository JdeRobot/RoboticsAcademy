import BuildRoundedIcon from "@mui/icons-material/BuildRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { useIDE } from "jderobot-ide-interface";
import { Dropdown } from "./Dropdown";
import React from "react";

/** Select an IDE tool and hide the menu when there are no tools to switch. */
const TerminateUniverseButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  const toggles = IDE.toggleTools.list();

  if (toggles.length === 0) {
    return <></>;
  }

  return (
    <Dropdown
      id="tool"
      title="Switch Tool"
      width={300}
      setter={IDE.toggleTools.set}
      possibleValues={toggles}
    >
      <BuildRoundedIcon htmlColor={theme.palette.text} />
    </Dropdown>
  );
};

export default TerminateUniverseButton;
