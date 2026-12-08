// Stops shown in the UI
const stops = [
  { name: "Front doors", description: "Front entrance to REPF B4" },
  { name: "Island next to door", description: "Table next to front door." },
  { name: "End of long hallway", description: "The end of the hallway. Past all the lockers." },
  { name: "Pillar next to long hallway", description: "Big concrete pillar nearest to the door. Next to the other concrete pillar." },
  { name: "Back door", description: "Mysterious back door next to the white board. No one knows where this leads." }
];

// UI elements
const tourMode = document.getElementById("tourMode");
const guideMode = document.getElementById("guideMode");
const summonButton = document.getElementById("summonButton");
const tourPanel = document.getElementById("tourPanel");
const startTourButton = document.getElementById("startTourButton");
const destinationPanel = document.getElementById("destinationPanel");
const destinationSelect = document.getElementById("destinationSelect");
const goButton = document.getElementById("goButton");
const cancelButton = document.getElementById("cancelButton");

const connectionStatus = document.getElementById("connectionStatus");
const navigationStatus = document.getElementById("navigationStatus");
const locationInfo = document.getElementById("locationInfo");
const logBox = document.getElementById("log");

// Mode switching
function setMode(mode) {
    currentMode = mode;

    tourMode.classList.toggle("active", mode === "tour");
    guideMode.classList.toggle("active", mode === "guide");

    tourPanel.style.display = mode === "tour" ? "block" : "none";
    destinationPanel.style.display = mode === "guide" ? "block" : "none";
}

tourMode.addEventListener("click", () => setMode("tour"));
guideMode.addEventListener("click", () => setMode("guide"));

// Populate destinations
function populateDestinations() {
    destinationSelect.innerHTML = "";

    stops.forEach((stop, index) => {
        destinationSelect.add(new Option(stop.name, index));
    });

    destinationSelect.disabled = false;
    goButton.disabled = false;

    destinationSelect.selectedIndex = 0;
    destinationSelect.dispatchEvent(new Event("change"));
}

async function post(path, body = {}) {
    try {
        await fetch(path, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(body)
        });
    } catch (error) {
        navigationStatus.textContent = "Status: Could not reach the server";
    }
}

startTourButton.addEventListener("click", () => {
    locationInfo.textContent = "Starting the tour...";
    post("/start", { tour: true, send: true });
});

goButton.addEventListener("click", () => {
    const stop = stops[Number(destinationSelect.value)];

    if (stop) {
        locationInfo.textContent = `Navigating to ${stop.name}`;
        post("/start", { stop: stop.name, send: true });
    }
});

cancelButton.addEventListener("click", () => post("/cancel"));

summonButton.addEventListener("click", () => {
    if (!selectedMapPoint) {
        navigationStatus.textContent = "Status: Select a location on the map first";
        return;
    }

    navigationStatus.textContent = "Status: Sending summon request...";

    post("/summon", {
        x: selectedMapPoint.x,
        y: selectedMapPoint.y
    });
});

// Poll the server once a second. A failed poll just means "disconnected", and the next poll reconnects by itself.
async function refreshStatus() {
    try {
        const status = await (await fetch("/status")).json();
        connectionStatus.textContent = "Server: Connected";
        connectionStatus.style.color = "green";
        if (status.running) {
            navigationStatus.textContent = "Status: Running";
        } else if (status.code === null) {
            navigationStatus.textContent = "Status: Idle";
        } else if (status.code === 0) {
            navigationStatus.textContent = "Status: Finished, succeeded";
        } else {
            navigationStatus.textContent = `Status: Stopped (exit code ${status.code})`;
        }
        logBox.textContent = status.log.join("\n");

        // Take information from tour_manager.py and display it in the UI
        for (const line of status.log) {
            const going = line.match(/Going to '(.+?)'/);
            const arrived = line.match(/Arrived at (.+?): /);
            if (going) {
                locationInfo.textContent = `Navigating to ${going[1]}`;
            } else if (arrived) {
                const stop = stops.find(s => s.name === arrived[1]);
                if (stop) {
                    locationInfo.textContent = stop.description;
                }
            }
        }
        logBox.scrollTop = logBox.scrollHeight;
    } catch (error) {
        connectionStatus.textContent = "Server: Disconnected";
        connectionStatus.style.color = "red";
    }
}

// Map elements

// Map elements
const mapImage = document.getElementById("mapImage");
const mapMarker = document.getElementById("mapMarker");
const selectedLocation = document.getElementById("selectedLocation");

// Map metadata from repfB4_map.yaml
const MAP_WIDTH = 342;
const MAP_HEIGHT = 434;
const MAP_RESOLUTION = 0.05;
const MAP_ORIGIN_X = -11.261;
const MAP_ORIGIN_Y = -12.993;

// Currently selected map location
let selectedMapPoint = null;

// Convert a click on the displayed image into ROS map coordinates
function mapClickToCoordinates(event, image) {
    const rect = image.getBoundingClientRect();

    const px = (event.clientX - rect.left) * (MAP_WIDTH / rect.width);
    const py = (event.clientY - rect.top) * (MAP_HEIGHT / rect.height);

    return {
        x: MAP_ORIGIN_X + (px + 0.5) * MAP_RESOLUTION,
        y: MAP_ORIGIN_Y + (MAP_HEIGHT - py - 0.5) * MAP_RESOLUTION
    };
}

// Detect clicks on the map
mapImage.addEventListener("click", (event) => {
    const rect = mapImage.getBoundingClientRect();

    // Convert click into map coordinates
    selectedMapPoint = mapClickToCoordinates(event, mapImage);

    // Display marker
    mapMarker.style.display = "block";
    mapMarker.style.left =
        `${((event.clientX - rect.left) / rect.width) * 100}%`;
    mapMarker.style.top =
        `${((event.clientY - rect.top) / rect.height) * 100}%`;

    // Display coordinates
    selectedLocation.textContent =
        `Selected location: X=${selectedMapPoint.x.toFixed(2)}, Y=${selectedMapPoint.y.toFixed(2)}`;
});


// Initial setup
populateDestinations();
setMode("tour");
setInterval(refreshStatus, 1000);
refreshStatus();