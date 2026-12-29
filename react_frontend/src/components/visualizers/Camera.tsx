import React from "react";
import { useEffect, useReducer, useRef, useState } from "react";

type CameraState = {
  isCameraPause: boolean;
  isVisualReady: boolean;
  countFrames: number;
  startTime: number;
};

import VideocamOffOutlinedIcon from "@mui/icons-material/VideocamOffOutlined";
import WebGUIContainer from "Components/exercise/WebGUIContainer";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { events, ManagerMsg, states } from "jderobot-commsmanager";
import { useIDE } from "jderobot-ide-interface";
import {
  StyledCameraError,
  StyledWebCamVideo,
} from "Styles/visualizers/Camera.styles";

type CameraAction =
  | { type: "cameraPause"; payload: boolean }
  | { type: "visiualReady"; payload: boolean }
  | { type: "updateCountFrames"; payload: { countFrames: number } }
  | { type: "udpateStartTime"; payload: { startTime: number } };

// webRTC error message
const cameraErrorMessages: Record<string, string> = {
  NotAllowedError: "Camera access denied by the user.",
  OverconstrainedError:
    "The camera is already being used by another application or tab",
  NotFoundError: "No media devices found.",
  DevicesNotFoundError: "No media devices found.",
};

// reducer initial state
const initialState: CameraState = {
  isCameraPause: false,
  isVisualReady: false,
  countFrames: 0,
  startTime: 0,
};
// reducer func
const reducer = (state: CameraState, action: CameraAction): CameraState => {
  switch (action.type) {
    case "cameraPause":
      return { ...state, isCameraPause: action.payload };
    case "visiualReady":
      return { ...state, isVisualReady: action.payload };
    case "updateCountFrames":
      return { ...state, countFrames: action.payload.countFrames };
    case "udpateStartTime":
      return { ...state, startTime: action.payload.startTime };

    default:
      return state;
  }
};

// time frame size
const timeFrameSize = 20;

// camera
const Camera = () => {
  const IDE = useIDE();
  const theme = useAcademyTheme();
  const [state, setState] = useState<string>("Connecting to media device.");
  const [mediaStream, setMediaStream] = useState<MediaStream | null>(null);
  const videoRef = useRef<HTMLVideoElement>(null);
  const lastFrameTime = useRef<string>(""); // Time of the last frame sent
  const [{ isCameraPause, isVisualReady, countFrames, startTime }, dispatch] =
    useReducer(reducer, initialState);

  useEffect(() => {
    if (isVisualReady) {
      startWebcam();
    } else {
      stopWebcam();
    }
  }, [isVisualReady]);

  useEffect(() => {
    return () => {
      if (isVisualReady) {
        stopWebcam();
      }
    };
  }, [mediaStream]);

  const startWebcam = async () => {
    try {
      const stream = await navigator.mediaDevices.getUserMedia({
        video: {
          facingMode: "user", // Request the front camera (selfie camera)
        },
      });
      if (videoRef.current) {
        videoRef.current.srcObject = stream;
      }
      setMediaStream(stream);
    } catch (error: unknown) {
      if (error instanceof DOMException || error instanceof TypeError) {
        const errorMessage = cameraErrorMessages[error.name];
        setState(errorMessage ? errorMessage : `Something went wrong!`);
        console.error("Error accessing webcam", error);
      }
    }
  };

  const stopWebcam = () => {
    if (mediaStream) {
      mediaStream.getTracks().forEach((track) => {
        track.stop();
      });
      setMediaStream(null);
    }
  };

  // Función para capturar un fotograma del video y convertirlo en una matriz CV_8UC4
  const captureFrame = () => {
    const video = videoRef.current;
    const canvas = document.createElement("canvas");
    const ctx = canvas.getContext("2d");

    if (video && canvas && ctx) {
      // Establecer el tamaño del canvas igual al tamaño del video
      canvas.width = 320;
      canvas.height = 240;

      // Dibujar el frame del video en el canvas
      ctx.drawImage(video, 0, 0, canvas.width, canvas.height);

      // Obtener los datos de la imagen (array de píxeles RGBA)
      const imageDataURL = canvas.toDataURL("image/jpeg");

      const performance_t = performance.now();
      const time = performance_t
        .toFixed(5)
        .toString()
        .padStart(timeFrameSize, "0");
      // Codificamos en base64
      // Enviar la matriz por WebSocket
      if (IDE.manager !== null) {
        lastFrameTime.current = time;
        IDE.manager.send("gui", `pick${imageDataURL}${time}`);
      }
    }
  };

  // handle and udpate camera state, depending on RAM state
  useEffect(() => {
    if (IDE.manager === null) {
      return;
    }

    const stateCallback = (message: ManagerMsg) => {
      const state = message.data.state;

      if (state === states.TOOLS_READY) {
        dispatch({ type: "visiualReady", payload: true });
      }
      if (state === states.RUNNING) {
        dispatch({ type: "cameraPause", payload: false });
        dispatch({
          type: "udpateStartTime",
          payload: { startTime: performance.now() },
        });
      } else if (state === states.PAUSED) {
        dispatch({ type: "cameraPause", payload: true });
        IDE.manager.send("gui", `introspection:${0}/${0}`);

        dispatch({
          type: "updateCountFrames",
          payload: { countFrames: 0 },
        });
      }
    };

    const updateCallback = (message: ManagerMsg) => {
      const time = message.data.update.time;
      // Ignore the acks of older frames or of the video. An empty time asks for the first frame
      const isLastFrame = time === "" || time === lastFrameTime.current;

      if (
        message.data.update.ack_img === "ack" &&
        isLastFrame &&
        !isCameraPause
      ) {
        captureFrame(); // call next frame

        const prevTime = Number(message.data.update.time);
        const currTime = performance.now();
        const latency = currTime - prevTime;

        //count frames
        dispatch({
          type: "updateCountFrames",
          payload: { countFrames: countFrames + 1 },
        });

        const elapsedTime = currTime - startTime;
        // udpate after 1s
        if (elapsedTime >= 1000) {
          const fps = Math.ceil(countFrames / (elapsedTime / 1000)).toFixed(0);

          // udpate fps
          IDE.manager.send("gui", `introspection:${fps}/${latency.toFixed(0)}`);

          // reset count frames
          dispatch({
            type: "updateCountFrames",
            payload: { countFrames: 0 },
          });

          // reset start time
          dispatch({
            type: "udpateStartTime",
            payload: { startTime: currTime },
          });
        }
      }
    };

    IDE.manager.subscribe(events.STATE_CHANGED, stateCallback);

    if (isVisualReady && mediaStream !== null) {
      IDE.manager.subscribe(events.UPDATE, updateCallback);
    }

    return () => {
      IDE.manager.unsubscribe(events.STATE_CHANGED, stateCallback);

      if (isVisualReady && mediaStream !== null) {
        IDE.manager.unsubscribe(events.UPDATE, updateCallback);
      }
    };
  }, [
    IDE.manager,
    isCameraPause,
    isVisualReady,
    mediaStream,
    startTime,
    countFrames,
  ]);

  // The ack of a frame can be lost while paused or without webcam, so start again
  useEffect(() => {
    if (
      IDE.manager !== null &&
      IDE.manager.getState() === states.RUNNING &&
      mediaStream !== null &&
      !isCameraPause
    ) {
      captureFrame();
    }
  }, [mediaStream, isCameraPause]);

  useEffect(() => {
    if (IDE.manager === null || !IDE.toolState.get("webcam")) {
      dispatch({ type: "visiualReady", payload: false });
      return;
    }

    const state = IDE.manager.getState();

    if (state === states.TOOLS_READY) {
      dispatch({ type: "visiualReady", payload: true });
    }

    if (state === states.RUNNING) {
      dispatch({ type: "visiualReady", payload: true });
      dispatch({ type: "cameraPause", payload: false });
      dispatch({
        type: "udpateStartTime",
        payload: { startTime: performance.now() },
      });
    }

    if (state === states.PAUSED) {
      dispatch({ type: "visiualReady", payload: true });
      dispatch({ type: "cameraPause", payload: true });
      IDE.manager.send("gui", `introspection:${0}/${0}`);

      dispatch({
        type: "updateCountFrames",
        payload: { countFrames: 0 },
      });
    }

    captureFrame();
  }, [IDE.toolState.get("webcam")]);

  return (
    <WebGUIContainer>
      {mediaStream === null && (
        <StyledCameraError color={theme.palette.error}>
          <VideocamOffOutlinedIcon htmlColor={theme.palette.error} />
          {state.length > 0 && <h3>{state}</h3>}
        </StyledCameraError>
      )}
      <StyledWebCamVideo
        ref={videoRef}
        autoPlay
        visible={mediaStream !== null}
      />
    </WebGUIContainer>
  );
};

export default Camera;
