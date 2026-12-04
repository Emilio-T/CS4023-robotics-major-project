
const ROSBRIDGE_URL = "ws://localhost:9090";

// Add destinations here later.
const stops = [
  {
    name: "Front doors",
    description: "Front entrance to REPF B4",
    x: -4.371,
    y: -11.032,
    yaw: -2.214
  },

  {
    name: "Island next to door",
    description: "Table next to front door.",
    x: -5.310,
    y: -8.298,
    yaw: -2.190
  },

  {
    name: "End of long hallway",
    description: "The end of the hallway. Past all the lockers.",
    x: -9.338,
    y: -0.519,
    yaw: 2.717
  },

  {
    name: "Pillar next to long hallway",
    description: "Big concrete pillar nearest to the door. Next to the other concrete pillar.",
    x: -2.730,
    y: -2.314,
    yaw: 2.694
  },

  {
    name: "Back door",
    description: "Mysterious back door next to the white board. No one knows where this leads.",
    x: 2.771,
    y: -0.440,
    yaw: -0.537
  }
];

let ros = null;
let navigationClient = null;
let currentMode = "tour";

// UI elements
const tourMode = document.getElementById("tourMode");
const guideMode = document.getElementById("guideMode");
const summonButton = document.getElementById("summonButton");
const destinationPanel = document.getElementById("destinationPanel");
const destinationSelect = document.getElementById("destinationSelect");
const goButton = document.getElementById("goButton");

const connectionStatus = document.getElementById("connectionStatus");
const robotPosition = document.getElementById("robotPosition");
const navigationStatus = document.getElementById("navigationStatus");
const locationInfo = document.getElementById("locationInfo");

// Mode switching
function setMode(mode) {
    currentMode = mode;

    tourMode.classList.toggle("active", mode === "tour");
    guideMode.classList.toggle("active", mode === "guide");

    destinationPanel.style.display =
        mode === "guide" ? "block" : "none";

    navigationStatus.textContent = `Status: ${mode} mode`;
}

tourMode.addEventListener("click", () => setMode("tour"));
guideMode.addEventListener("click", () => setMode("guide"));

// Populate destinations
function populateDestinations() {
    destinationSelect.innerHTML = "";

    stops.forEach((stop, index) => {
        destinationSelect.add(
            new Option(stop.name, index)
        );
    });

    destinationSelect.disabled = false;
    goButton.disabled = false;

    destinationSelect.selectedIndex = 0;
    destinationSelect.dispatchEvent(new Event("change"));
}

destinationSelect.addEventListener("change", () => {
    const index = Number(destinationSelect.value);
    const stop = stops[index];

    if (!stop) {
        locationInfo.textContent = "Select a destination to view information.";
        return;
    }

    locationInfo.textContent = stop.description;
});

// ROS connection
function connectToROS() {
    ros = new ROSLIB.Ros({
        url: ROSBRIDGE_URL
    });

    ros.on("connection", () => {
        connectionStatus.textContent = "ROS: Connected";
        connectionStatus.style.color = "green";
    });

    ros.on("error", () => {
        connectionStatus.textContent = "ROS: Connection error";
        connectionStatus.style.color = "red";
    });

    ros.on("close", () => {
        connectionStatus.textContent = "ROS: Disconnected";
        connectionStatus.style.color = "red";
    });

    navigationClient = new ROSLIB.ActionClient({
        ros: ros,
        serverName: "/navigate_to_pose",
        actionName: "nav2_msgs/action/NavigateToPose"
    });

    // Read the robot's estimated AMCL position.
    const poseListener = new ROSLIB.Topic({
        ros: ros,
        name: "/amcl_pose",
        messageType: "geometry_msgs/msg/PoseWithCovarianceStamped"
    });

    poseListener.subscribe((message) => {
        const position = message.pose.pose.position;

        robotPosition.textContent =
            `Robot position: x=${position.x.toFixed(2)}, y=${position.y.toFixed(2)}`;
    });
}

// Send navigation goal
function navigateToStop(stop) {
    if (!ros || ros.isConnected !== true) {
        navigationStatus.textContent = "Status: ROS is not connected";
        return;
    }

    const yaw = stop.yaw || 0;

    const goal = new ROSLIB.Goal({
        actionClient: navigationClient,
        goalMessage: {
            pose: {
                header: {
                    frame_id: "map"
                },
                pose: {
                    position: {
                        x: stop.x,
                        y: stop.y,
                        z: 0
                    },
                    orientation: {
                        x: 0,
                        y: 0,
                        z: Math.sin(yaw / 2),
                        w: Math.cos(yaw / 2)
                    }
                }
            }
        }
    });

    goal.on("feedback", () => {
        navigationStatus.textContent = "Status: Navigating";
    });

    goal.on("result", () => {
        navigationStatus.textContent = "Status: Navigation finished";
    });

    goal.send();
}

goButton.addEventListener("click", () => {
    const index = Number(destinationSelect.value);
    const stop = stops[index];

    if (currentMode === "guide" && stop) {
        navigationStatus.textContent =
            `Selected destination: ${stop.name}`;

        console.log("Selected stop:", stop);
        console.log("Coordinates:", stop.x, stop.y, stop.yaw);
    }
});

// Summon needs a user location in the map frame.
summonButton.addEventListener("click", () => {
    navigationStatus.textContent =
        "Status: User location is not available yet";
});

// Initial setup
populateDestinations();
setMode("tour");
connectToROS();
