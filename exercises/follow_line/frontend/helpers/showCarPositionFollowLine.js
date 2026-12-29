export const getCarPose = (circuit, position) => {
  var scaleX, scaleY, offsetX, offsetY;
  let ackMultiplier = 1;
  let angle = 0; // Degrees, for images that are rotated with respect to the world
  let pose = position.substring(1, position.length - 1);
  let pos = pose.split(",").map(function (item) {
    return parseFloat(item);
  });

  switch (circuit) {
    case "default":
      scaleY = 1.25;
      offsetY = 77;
      scaleX = -2.6;
      offsetX = 151;
      break;
    case "montmelo":
      scaleY = 2.1;
      offsetY = 77;
      scaleX = -1.3;
      offsetX = 151;
      break;
    case "montreal":
      scaleY = 0.685;
      offsetY = 77;
      scaleX = -0.48;
      offsetX = 151;
      break;
    case "ngb":
      scaleY = 1.5;
      offsetY = 77;
      scaleX = -1.495;
      offsetX = 151;
      break;
    case "monaco":
      scaleY = 0.728;
      offsetY = 81;
      scaleX = -0.875;
      offsetX = 144;
      angle = 134;
      break;
    default:
      scaleY = 1.25;
      offsetY = 77;
      scaleX = -2.6;
      offsetX = 151;
      break;
  }

  const cos = Math.cos((angle * Math.PI) / 180);
  const sin = Math.sin((angle * Math.PI) / 180);
  const posX = pos[0] * cos - pos[1] * sin;
  const posY = pos[0] * sin + pos[1] * cos;

  var x = (Math.round(posX) * scaleX) / ackMultiplier + offsetX;
  var y = (Math.round(posY) * scaleY) / ackMultiplier + offsetY;

  return [x, y];
};
