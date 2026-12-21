import React, { useEffect, useRef } from "react";
import { type Params, useLoaderData } from "react-router";
import { lazy, Suspense } from "react";
import WebGUIPreview from "Components/visualizers/WebGUIPreview";
import ExerciseContainer from "Components/layouts/ExerciseContainer";
import { exitProject, getProjectData } from "Api";
import WebGUILoading from "Components/visualizers/WebGUILoading";
import { type ExerciseData } from "Types/exercises";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { BasicHeader } from "Components/headers";
import {
  StyledErrorContainer,
  StyledErrorMessage,
} from "Styles/pages/Project.styles";

/** Open the exercise named by the studio URL before rendering the editor. */
export const loader = async ({
  params,
}: {
  params: Params<string>;
}): Promise<Omit<ExerciseData, "worlds">> => {
  return await getProjectData(params.proj_id);
};

/**
 * Load the exercise WebGUI with a fallback if the import fails. Release the
 * project session on pagehide or when leaving the route.
 */
const Exercise = () => {
  const hasRender = useRef(false);
  const data = useLoaderData<Omit<ExerciseData, "worlds">>();

  const WebGui = lazy(async () => {
    return import(`exercises/${data.exercise_id}/frontend/WebGUI.tsx`).catch(
      (error) => {
        console.error("Component Failed Loading:", error);
        return { default: WebGUIPreview };
      },
    );
  });

  useEffect(() => {
    const handleUnload = () => {
      exitProject();
    };

    window.addEventListener("pagehide", handleUnload);

    return () => {
      window.removeEventListener("pagehide", handleUnload);
      // This is to fix this: fires twice thanks to react Strict mode
      if (hasRender.current || process.env.NODE_ENV !== "development") {
        exitProject();
      }
      hasRender.current = true;
    };
  }, []);

  return (
    <>
      <ExerciseContainer
        multiLanguage={data.tags.includes("MULTILANGUAGE")}
        additionalEntrypoints={data.entrypoints}
        project={data.exercise_id}
        name={data.name}
        url={data.url !== "" ? data.url : undefined}
      >
        <Suspense fallback={<WebGUILoading />}>
          <WebGui />
        </Suspense>
      </ExerciseContainer>
    </>
  );
};

/** Show the single-session warning when the studio route fails to load. */
export const ErrorBoundary = () => {
  const theme = useAcademyTheme();

  return (
    <>
      <BasicHeader />
      <StyledErrorContainer bgColor={theme.palette.bg}>
        <StyledErrorMessage color={theme.palette.error}>
          You have open a Robotics Academy exercise in another tab or window
        </StyledErrorMessage>
        <StyledErrorMessage color={theme.palette.error}>
          You can only have one open at a time
        </StyledErrorMessage>
        <StyledErrorMessage color={theme.palette.error}>
          Close the other instance or exit the exercise and refresh the page to
          continue
        </StyledErrorMessage>
      </StyledErrorContainer>
    </>
  );
};

export default Exercise;
