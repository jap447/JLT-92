# HW5 control writeup

Names / NetIDs: Terrence Pierce (tcp65), Juan Palaez (jap447), Stefanie Rivera-Osorio (sar344)

For each trial, link a public or unlisted YouTube video showing the physical robot and the Foxglove view with the reference and actual paths visible.

## Q1.3: Pure pursuit

RRT path video: [![Q3.5 MPC arena trial](https://img.youtube.com/vi/ANFkdzdi4qI/0.jpg)](https://youtu.be/ANFkdzdi4qI)

### Near-goal oscillation (5 points)

Why does the robot oscillate when it is close to the goal? 

*How far the lookahead point is off to one side has a bigger effect near the goal. Since the point is closer, the robot turns more sharply to correct for the same sideways error. If it turns too far before the next update, the point ends up on the other side and the robot turns back the other way. This keeps happening, so the robot swings back and forth near the goal.*

## Q2.4: PID

Wave video: [![Q2.4 PID wave trial](https://img.youtube.com/vi/20StAE1QFk8/0.jpg)](https://youtu.be/20StAE1QFk8)

Left-turn video: [![Q2.4 PID left-turn trial](https://img.youtube.com/vi/kzuyD2rN4Ag/0.jpg)](https://youtu.be/kzuyD2rN4Ag)

### PID error graphs

Embed screenshots of the Foxglove tracking-error and cross-track-error graphs for each final trial. Show the full trial with readable time axes and graph labels.

Wave trial error-graph screenshots:
![](IMG_2916.png)
![](IMG_8304.png)
![](IMG_4127.png)

Left-turn trial error-graph screenshots:
![](IMG_1466.png)
![](IMG_3599.png)
![](IMG_4708.png)

### PID gains and tuning

| Final gains used on both paths | Value |
| --- | --- |
| kp | 5 |
| ki | 3 |
| kd | 8 |

Explain how you tuned these gains for both paths.

*We used gains of 5 for proportional, 3 for integral, and 8 for derivate.*

*For the PID tuning we initially applied a Ziegler-Nichols method where we only used proportional gain and then used the response to gauge a rough idea of the right magnitudes and relative magnitudes. Then based on the response, we iterated. For instance if we noticed a constant overshoot, we increased integral gain. For oscillating, we increased our derivate gain.*

## Q3.5: MPC

Arena line and obstacle detour video:
MPC video: (https://www.youtube.com/watch?v=RlCLNgLLhmc)
Justify your final settings. What tradeoffs did you observe when varying the prediction horizon and sample count? How do the supplied cost weights balance target attraction against collision penalties?

In the final settings we saw sufficient realtime functionality and foresight, i.e. no collisions with obstacles, smooth braking, a fairly good path, etc. This happened to be close to the default values (K= 11, T=21) used after iteration and determining those were adaquately successful. With a shorter prediction horizon, the robot would act choppy and too late to obstacles and get stuck in local minima of the cost function. With longer prediction horizon, it was generally smoother and better at avoiding obstacles but this causes higher computer loads. In terms of sample count, if this is too low then sometimes the robot might not find a good path nearby obstacles (which is why on the quiz higher sample is good for high density obstacles) but higher sample count causes higher compute times. Collision is weighted much higher which means collision events are a much larger deterant and the robot will avoid collisions at all costs. This makes sense from a safety perspective because a robot can correct its path but if it runs into a wall or godforbid a person, it could cause damage to itself or others in a real-world application. 

## AI usage

Did your group use generative AI? If yes, paste the prompts you used, describe how you used the responses, and explain how you checked your work. If no, write “We did not use generative AI.”

* Used AI (GPT6) to vectorize my answer for Q2.1: "Can you help me vectorize the following function: for i in range(len(path_xytv)): distance = np.linalg.norm(path_xytv[i,:2] - pose[:2]); if distance >= distance_lookahead:; return i"
* Used AI (Opus 5.5) to optimize Q3.3: " `for i in range(len(rollouts)):` this is how i started my for loop is this correct?" which said that it was correct but that it would be better to use a vectorized approach. That is what we ended up using and it passed those tests.

## Feedback

Record time spent and feedback.
12 hours, tuning was frustrating