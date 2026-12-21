/* eslint-disable react/react-in-jsx-scope */
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { events, ManagerMsg } from "jderobot-commsmanager";
import { StyledStatusBarEntry, useIDE } from "jderobot-ide-interface";
import { useEffect, useState } from "react";

type FrequenciesData = {
  brain: number;
  gui: number;
  rtf: number;
  fps: number;
  lat: number;
};

/**
 * Show application frequency from manager updates. Negative values hide the
 * real-time factor, frame rate or latency.
 */
const Frequencies = () => {
  const theme = useAcademyTheme();
  const IDE = useIDE();
  const [frequencies, setFrequencies] = useState<FrequenciesData>({
    brain: 0,
    gui: 0,
    rtf: -1,
    fps: -1,
    lat: -1,
  });

  useEffect(() => {
    if (IDE.manager === null) {
      return;
    }

    const updateCallback = (message: ManagerMsg) => {
      const update = message.data.update;
      if (update.brain) {
        setFrequencies(update);
      }
    };

    IDE.manager.subscribe(events.UPDATE, updateCallback);

    return () => {
      IDE.manager.unsubscribe(events.UPDATE, updateCallback);
    };
  }, [IDE.manager]);

  return (
    <>
      <StyledStatusBarEntry
        text={theme.palette.text}
        title="Application Frequency"
      >
        <label>{`App: ${frequencies.brain.toFixed(0)} Hz`}</label>
      </StyledStatusBarEntry>
      {/* <StyledStatusBarEntry text={theme.palette.text} title="WebGUI Frequency">
        <label>{`Gui: ${frequencies.gui.toFixed(0)} Hz`}</label>
      </StyledStatusBarEntry> */}
      {frequencies.rtf >= 0 && (
        <StyledStatusBarEntry
          text={theme.palette.text}
          title="Real Time Factor"
        >
          <label>{`RTF: ${frequencies.rtf}`}</label>
        </StyledStatusBarEntry>
      )}
      {frequencies.fps >= 0 && (
        <StyledStatusBarEntry text={theme.palette.text} title="Fps">
          <label>{`Fps: ${
            frequencies.fps < 10
              ? frequencies.fps === 0
                ? `0`
                : `0${frequencies.fps}`
              : frequencies.fps
          }`}</label>
        </StyledStatusBarEntry>
      )}
      {frequencies.lat >= 0 && (
        <StyledStatusBarEntry text={theme.palette.text} title="Latency">
          <label>{`Lat: ${
            frequencies.lat >= 1000
              ? `${(frequencies.lat / 1000).toFixed(0)} s`
              : `${frequencies.lat} ms`
          }`}</label>
        </StyledStatusBarEntry>
      )}
    </>
  );
};

export default Frequencies;
