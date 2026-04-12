const firstSection = document.getElementById('first-section');
const mouseCube = document.getElementById('mouse-cube');
const cubeSize = 28;

function getFirstSectionBounds() {
  const rect = firstSection.getBoundingClientRect();
  return {
    left: rect.left + window.scrollX,
    top: rect.top + window.scrollY,
    right: rect.right + window.scrollX,
    bottom: rect.bottom + window.scrollY
  };
}

function moveCubeWithinBounds(mouseX, mouseY) {
  const bounds = getFirstSectionBounds();
  let nextLeft = mouseX - cubeSize / 2;
  let nextTop = mouseY - cubeSize / 2;

  if (nextLeft < bounds.left) {
    nextLeft = bounds.left;
  }
  if (nextTop < bounds.top) {
    nextTop = bounds.top;
  }
  if (nextLeft + cubeSize > bounds.right) {
    nextLeft = bounds.right - cubeSize;
  }
  if (nextTop + cubeSize > bounds.bottom) {
    nextTop = bounds.bottom - cubeSize;
  }

  mouseCube.style.left = `${nextLeft}px`;
  mouseCube.style.top = `${nextTop}px`;
}

document.addEventListener('mousemove', (event) => {
  moveCubeWithinBounds(event.pageX, event.pageY);
});

const initialBounds = getFirstSectionBounds();
mouseCube.style.left = `${initialBounds.left}px`;
mouseCube.style.top = `${initialBounds.top}px`;
