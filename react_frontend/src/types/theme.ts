import { Theme } from "jderobot-ide-interface";

/** Extend the IDE theme with a theme switcher and 3D viewer colors. */
export interface AcademyTheme extends Theme {
  switch: (themeType: string) => void;
  viewer3d: {
    grid: string;
    background: string;
  };
}
