import { StyledHeaderButton } from "Styles/headers/HeaderMenu.styles";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import FileDownloadRoundedIcon from "@mui/icons-material/FileDownloadRounded";
import SyncRoundedIcon from "@mui/icons-material/SyncRounded";
import { publish, subscribe, unsubscribe, zipCodeFiles } from "Helpers/utils";
import { useEffect, useRef, useState } from "react";
import React from "react";
import JSZip from "jszip";
import { getFileList } from "Api";
import { useError } from "jderobot-ide-interface";

const AUTO_SAVE_TIMEOUT_MS = 5000;

const DownloadButton = ({ project }: { project: string }) => {
  const theme = useAcademyTheme();
  const { error } = useError();
  const isCodeUpdatedRef = useRef<boolean | undefined>(undefined);
  const autoSaveTimeoutRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const autoSaveStartRef = useRef<number | null>(null);
  const [loading, setLoading] = useState<boolean>(false);

  const updateCode = (data?: boolean) => {
    isCodeUpdatedRef.current = data;
  };

  useEffect(() => {
    const onAutoSaveCompleted = () => {
      updateCode(true);
    };
    subscribe("autoSaveCompleted", onAutoSaveCompleted);

    return () => {
      unsubscribe("autoSaveCompleted", onAutoSaveCompleted);
      if (autoSaveTimeoutRef.current !== null) {
        clearTimeout(autoSaveTimeoutRef.current);
      }
    };
  }, []);

  const saveFile = async (save?: boolean) => {
    if (save === undefined) {
      if (autoSaveTimeoutRef.current !== null) {
        clearTimeout(autoSaveTimeoutRef.current);
      }
      setLoading(true);
      autoSaveStartRef.current = Date.now();
      publish("autoSave");
      updateCode(false);
    }

    if (!isCodeUpdatedRef.current) {
      if (
        autoSaveStartRef.current !== null &&
        Date.now() - autoSaveStartRef.current >= AUTO_SAVE_TIMEOUT_MS
      ) {
        autoSaveStartRef.current = null;
        setLoading(false);
        error(
          "Failed to save code before downloading. Please make sure a file is open and the backend is reachable.",
        );
        return;
      }
      autoSaveTimeoutRef.current = setTimeout(saveFile, 100, true);
      return;
    }
    autoSaveStartRef.current = null;
    autoSaveTimeoutRef.current = null;

    try {
      const zip = new JSZip();
      const files = await getFileList(project);
      await zipCodeFiles(zip, JSON.parse(files), project);

      const content = await zip.generateAsync({ type: "blob" });
      // Create a download link and trigger download
      const url = window.URL.createObjectURL(content);
      const a = document.createElement("a");
      a.style.display = "none";
      a.href = url;
      a.download = `${project}.zip`; // Set the downloaded file's name
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      window.URL.revokeObjectURL(url); // Clean up after the download
    } catch {
      error("Failed to download project files.");
    } finally {
      setLoading(false);
    }
  };

  return (
    <StyledHeaderButton
      bgColor={theme.palette.primary}
      hoverColor={theme.palette.secondary}
      roundness={theme.roundness}
      id="download-code"
      onClick={() => saveFile(undefined)}
      title="Download code"
      disabled={loading}
    >
      {loading ? (
        <SyncRoundedIcon htmlColor={theme.palette.text} id="loading-spin" />
      ) : (
        <FileDownloadRoundedIcon htmlColor={theme.palette.text} />
      )}
    </StyledHeaderButton>
  );
};

export default DownloadButton;
