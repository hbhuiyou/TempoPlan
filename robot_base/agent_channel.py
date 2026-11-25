"""Bridge a public session and an external agent for one experiment attempt."""
import json
import math
from pathlib import Path
import time

from .experiment import VisualReview
from .io import write_json
from .session import Action


def exchange_files(directory, name, request, *, timeout_s):
    """Publish an atomic request and wait for the agent's atomic JSON reply."""
    if not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("Declare a positive agent response wall-clock timeout")
    directory = Path(directory)
    response = directory / f"{name}.response.json"
    write_json(directory / f"{name}.request.json", request)
    deadline = time.monotonic() + timeout_s
    while True:
        if response.is_file():
            return json.loads(response.read_text(encoding="utf-8"))
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"Agent response wait exceeded {timeout_s} wall-clock seconds: {response}")
        time.sleep(min(.1, remaining))


class AgentPolicy:
    """Validate model decisions and execute exactly the plans they request."""

    def __init__(self, exchange, views, *, review_source="self_reviewed"):
        self.exchange = exchange
        self.views = tuple(views)
        self.review_source = review_source

    def _reply(self, name, observation, **context):
        reply = self.exchange(name, {**context, "observation": observation})
        images = {str(frame["rgb"]) for frame in observation["cameras"].values()
                  if isinstance(frame.get("rgb"), (str, Path))}
        if not isinstance(reply, dict) or reply.get("measurement_id") != observation["measurement_id"]:
            raise ValueError("Agent reply must cite the current measurement_id")
        reason = reply.get("reason")
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("Agent reply must include a reason")
        viewed = reply.get("viewed_images")
        if (not isinstance(viewed, list) or not viewed or
                any(not isinstance(path, str) or path not in images for path in viewed)):
            raise ValueError("Agent reply must cite images it inspected from the current observation")
        return reply

    def __call__(self, session):
        capabilities = {**session.capabilities(), "retry_endpoint": "single_move_tcp_pose"}
        views, feedback, index = self.views, [], 0
        while True:
            observation = session.observe(views)
            decision = self._reply(f"decision_{index:03d}", observation,
                                   capabilities=capabilities, previous_feedback=feedback)
            actions = decision.get("actions")
            if decision.get("finish") is True:
                if actions:
                    raise ValueError("A finish decision cannot include actions")
                return
            if not isinstance(actions, list) or not actions or any(
                not isinstance(row, dict) or not isinstance(row.get("name"), str) or
                not isinstance(row.get("parameters", {}), dict) for row in actions
            ):
                raise ValueError("Provide one or more public actions and their parameters")
            next_views = decision.get("next_views", views)
            if (not isinstance(next_views, (list, tuple)) or not next_views or
                    any(view not in capabilities["camera_views"] for view in next_views) or
                    len(next_views) != len(set(next_views))):
                raise ValueError("Select distinct declared camera views for the next observation")
            views = next_views
            retry_endpoint = decision.get("retry_endpoint", False)
            if type(retry_endpoint) is not bool:
                raise ValueError("retry_endpoint must be a JSON boolean")
            options = {"measurement_id": observation["measurement_id"], "retry_endpoint": retry_endpoint}
            if "arms" in capabilities:
                arm = decision.get("arm")
                if not isinstance(arm, str) or arm not in capabilities["arms"]:
                    raise ValueError("Select a declared arm for this plan")
                options["arm"] = arm
            elif "arm" in decision:
                raise ValueError("A single-arm session does not take an arm selection")
            feedback = session.execute_plan([Action(row["name"], row.get("parameters", {})) for row in actions],
                                            **options)
            if session.action_failed:
                return
            index += 1

    def review(self, observe):
        observation = observe(self.views)
        reply = self._reply("review", observation)
        verdict = reply.get("verdict")
        if not isinstance(verdict, str) or not verdict.strip():
            raise ValueError("Provide an explicit final visual verdict")
        return VisualReview(verdict, tuple(reply["viewed_images"]), self.review_source)
