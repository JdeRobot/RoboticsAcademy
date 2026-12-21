import React from "react";
import { ErrorProvider } from "jderobot-ide-interface";
import { AcademyThemeProvider } from "Contexts/AcademyThemeContext";
import { Outlet } from "react-router";

/** Share the academy theme and IDE error handling across both routes. */
const App = () => {
  return (
    <AcademyThemeProvider>
      <ErrorProvider>
        <Outlet />
      </ErrorProvider>
    </AcademyThemeProvider>
  );
};

export default App;
