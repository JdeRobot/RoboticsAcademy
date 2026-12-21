/* eslint-disable react/react-in-jsx-scope */
import PublicRoundedIcon from "@mui/icons-material/PublicRounded";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { useIDE } from "jderobot-ide-interface";
import { Dropdown } from "./Dropdown";

/** Select a project world and hide the menu when the list is empty. */
const TerminateUniverseButton = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();

  if (IDE.availableWorlds.length === 0) {
    return <></>;
  }

  return (
    <Dropdown
      id="world-selector"
      title="Switch world"
      width={360}
      setter={IDE.world.set}
      possibleValues={IDE.availableWorlds}
    >
      <PublicRoundedIcon htmlColor={theme.palette.text} />
    </Dropdown>
  );
};

export default TerminateUniverseButton;
