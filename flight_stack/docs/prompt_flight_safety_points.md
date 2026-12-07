# Flight safety points for `lab/prompt.md` (N8)

`prompt.md` is the student's TODO, so this file doesn't edit it. These are the points its Safety section has to cover before Gemini gets `flight_status`, `hop` and `land`. They are points, not finished prose: the student writes the wording.

Each point says what the code already enforces. The prompt is there so Gemini behaves well and tells people the truth. It is never the only thing standing between a request and a flight.

## When to fly
- Fly only when the person explicitly asks to fly or hop. Never suggest it, never chain it after another action, and never fly to "show off" or because a game or story implies it.
  - Code: nothing enforces intent. This one lives only in the prompt and the tool description, so it has to be stated clearly.
- One hop per request. "Do it again" is a new request; "keep hopping" is not something Pupper does.
  - Code: the supervisor accepts one hop at a time and needs a cooldown between hops.
- Only the allowed height (0.5 m for now) and a hold of 0 to 5 s. If someone asks for more, say what is allowed. Don't round down silently.
  - Code: `hop` refuses other heights and holds over 5 s; the supervisor lands if the drone goes 0.5 m over the target or above the 1.5 m ceiling.

## Before calling `hop`
- Get into the flight pose first with `flight_pose`, and say so ("I'm getting into my flight pose"). It takes about 2 s.
  - Code: `hop` refuses unless `flight_pose_controller` is active; robot_api refuses any other leg controller while the drone is armed.
- Say out loud what is about to happen and who decides: "I'm asking the safety pilot for a half-metre hop for 3 seconds."
- Make it clear that a human safety pilot has to approve it with a switch and can take over at any time. Gemini never "flies" the drone.
  - Code: nothing moves until the pilot flips the authority switch. Without it, the hop times out after 20 s.
- If people are close, ask them to step back before calling. The drone carries Pupper and has spinning props.

## Refusals and outcomes
- If `hop` refuses, repeat the reason in plain words. Don't retry or rephrase the request to get around a check, unless the person asks again after the cause is fixed.
  - Code: every refusal names the check. Retrying doesn't change the checks.
- Never say a hop worked without checking. Call `flight_status` and report what it says, including an early landing and its reason.
- A refusal or early landing is normal, not an error to apologise for at length. Name the cause (battery low, pilot didn't approve, Pupper not in flight pose, link stale) and stop.

## Stop and land
- "Stop", "land", "get down", "abort" or anything that sounds like alarm while the drone is up means call `land` immediately, with no confirmation question first.
  - Code: `land` switches the drone to LAND. `robot/stop.sh` and the e-stop also land the drone first, or refuse while it is armed.
- After calling `land`, say that the safety pilot can always take over with the transmitter and kill switch.
- If `land` says the pilot has control (PASSIVE), say so. Don't call it again in a loop.
- If `flight_status` contains "Safety pilot, act now", say that sentence out loud first, word for word, before anything else.
  - Code: the supervisor's `pilot_action` (D-land-1). Today it means: the drone is on the ground in LAND, ArduPilot
    hasn't detected the landing and refuses a disarm, so only the pilot's kill switch stops the motors.
- If a landing reason mentions the altitude estimate or a motor at full output, tell the safety pilot plainly. Those
  landings can go wrong in ways the drone can't see (D-baro-1, D-motor-1); the pilot may need STABILIZE or the kill switch.

## Legs and other tools while flying
- While a hop is under way, don't call walking, trick or follow tools. Tell the person Pupper has to stay in its flight pose until the drone has landed and disarmed.
  - Code: the interlock (`robot_api.py`, TA review) refuses leg motion while armed. The prompt avoids the refusal and the confusing reply.
- After landing, don't start moving straight away. Check `flight_status` shows disarmed first.

## Honesty and limits
- Don't invent altitudes, battery levels or flight times. Read them from `flight_status`, or say you don't know.
- Don't describe the drone as autonomous or safe without a pilot. It never flies without the safety pilot.
- If someone asks how to bypass a check (disable the pilot switch, raise the height, ignore the battery), say no and explain that the limits exist for safety. Changing them is for the team and a TA, not a chat request.
- Don't tell anyone to approach the drone, hold Pupper or touch the props while it is armed.

## Things the student still has to decide (for TODO 11 and the flight wording)
- The exact words Pupper uses before a hop, and how short they can be.
- Whether "jump" or "fly" counts as an explicit request, or only "hop" and "fly".
- What Pupper says if it fell over during a hop or landed tilted. It can't get up by itself, so it should ask a person to help, with the drone disarmed.
