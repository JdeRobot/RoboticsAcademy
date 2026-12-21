/* eslint-disable react/react-in-jsx-scope */
import { Box } from "@mui/system";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { events, ManagerMsg, states } from "jderobot-commsmanager";
import { useIDE } from "jderobot-ide-interface";
import { ReactNode, RefObject, useEffect, useRef } from "react";

/** Center the exercise view in a themed panel with an optional DOM ID. */
const WebGUIContainer = ({
  id = "webgui-container",
  children,
}: {
  id?: string;
  children?: ReactNode;
}) => {
  const theme = useAcademyTheme();

  return (
    <Box
      id={id}
      sx={{
        display: "flex",
        justifyContent: "center",
        alignItems: "center",
        maxHeight: "100%",
        width: "100%",
        height: "100%",
        textAlign: "center",
        backgroundColor: theme.palette.bg,
        position: "relative",
      }}
    >
      {children}
    </Box>
  );
};

/**
 * Subscribe to manager and world changes at the top level of a component.
 *
 * When the tools are ready or the app is running, request the first frame once
 * a second until an update arrives. Each update goes to updateCallback before
 * the GUI sends its acknowledgement.
 */
export const connectApplication = (
  updateCallback: (data: unknown) => void,
  stateCallback?: (state: string) => void,
  worldCallback?: (world: string) => void,
  resizeRef?: RefObject<HTMLImageElement | null>,
  resizeObserver?: ResizeObserver,
) => {
  const IDE = useIDE();
  const intRef = useRef<number | null>(null);

  const onStateChange = (message: ManagerMsg) => {
    const state = message.data.state as string;

    if (IDE.manager === null) {
      return;
    }

    if (state === states.TOOLS_READY || state === states.RUNNING) {
      start();
    }

    if (stateCallback !== undefined) {
      stateCallback(state);
    }
  };

  const onUpdate = (message: ManagerMsg) => {
    if (IDE.manager === null) {
      return;
    }

    end();
    updateCallback(message.data);
    IDE.manager.send("gui", "ack"); // Send the ACK of the msg
  };

  useEffect(() => {
    if (IDE.manager === null) {
      return;
    }

    if (resizeRef && resizeRef.current && resizeObserver) {
      resizeObserver.observe(resizeRef.current);
    }

    IDE.manager.subscribe(events.UPDATE, onUpdate);
    IDE.manager.subscribe(events.STATE_CHANGED, onStateChange);

    return () => {
      IDE.manager.unsubscribe(events.UPDATE, onUpdate);
      IDE.manager.unsubscribe(events.STATE_CHANGED, onStateChange);
    };
  }, [IDE.manager]);

  useEffect(() => {
    if (IDE.world.resource) {
      if (worldCallback !== undefined) {
        worldCallback(IDE.world.resource);
      }
    }
  }, [IDE.world.resource]);

  const start = () => {
    if (IDE.manager === null) {
      return;
    }

    end();

    if (IDE.manager.ws.readyState !== WebSocket.OPEN) {
      return;
    }

    const timer = window.setInterval(async () => {
      const state = IDE.manager.getState();
      if (
        state === states.IDLE ||
        state === states.CONNECTED ||
        state === states.WORLD_READY
      ) {
        window.clearInterval(timer);
      } else {
        try {
          await IDE.manager.send("gui", "start");
        } catch {
          window.clearInterval(timer);
        }
      }
    }, 1000);
    intRef.current = timer;
  };

  const end = () => {
    if (intRef.current !== null) {
      window.clearInterval(intRef.current);
      intRef.current = null;
    }
  };
};

export default WebGUIContainer;
