import json
def update_readme():

    with open("Tests/results/results.json", "r") as file:

        results = json.load(file)

    with open("readme.md", "r", encoding="utf-8") as file:

        readme = file.read()

    kinematics = results["kinematics"]
    vision = results["vision"]

    number_of_ik_tests = kinematics["successful_tests"] + kinematics["failed_tests"] + kinematics["max_iterations_reached"]
    # Kinematics General
    readme = replace_section(
        readme,
        "<!-- IK_GENERAL_START -->",
        "<!-- IK_GENERAL_END -->",
        f"""- Number of tests: {number_of_ik_tests} tests
- Reachable targets: {kinematics['successful_tests'] + kinematics['failed_tests']}/{number_of_ik_tests} 
- Reachable target success rate: {kinematics['successful_tests'] / (number_of_ik_tests - kinematics['max_iterations_reached'])  * 100:.2f}%
- Max iterations reached: {kinematics['max_iterations_reached']}/{number_of_ik_tests} ({kinematics['max_iterations_reached'] / number_of_ik_tests * 100:.2f}%)"""
    )

    # Kinematics Position
    readme = replace_section(
        readme,
        "<!-- IK_POSE_START -->",
        "<!-- IK_POSE_END -->",
        f"""- Max Position Error: {kinematics['max_pose_error']} m
- Min Position Error: {kinematics['min_pose_error']} m
- Mean Position Error: {kinematics['average_pose_error']} m"""
    )

    # Kinematics Orientation
    readme = replace_section(
        readme,
        "<!-- IK_ORIENTATION_START -->",
        "<!-- IK_ORIENTATION_END -->",
        f"""- Max Orientation Error: {kinematics['max_orientation_error']} rad ({kinematics['max_orientation_error'] * 180 / 3.14159} °)
- Min Orientation Error: {kinematics['min_orientation_error']} rad ({kinematics['min_orientation_error'] * 180 / 3.14159} °)
- Average Orientation Error: {kinematics['average_orientation_error']} rad ({kinematics['average_orientation_error'] * 180 / 3.14159} °)"""
    )

    # Vision General
    readme = replace_section(
        readme,
        "<!-- VISION_GENERAL_START -->",
        "<!-- VISION_GENERAL_END -->",
        f"""- Number of tests: {vision['successful_tests'] + vision['failed_tests']} tests
- Successful tests: {vision['successful_tests']}/{vision['successful_tests'] + vision['failed_tests']}
- Failed tests: {vision['failed_tests']}/{vision['successful_tests'] + vision['failed_tests']}
"""
    )

    # Vision Error
    readme = replace_section(
        readme,
        "<!-- VISION_ERROR_START -->",
        "<!-- VISION_ERROR_END -->",
        f"""- Max Position Error: {vision['max_error']} m
- Min Position Error: {vision['min_error']} m
- Mean Position Error: {vision['average_error']} m"""
    )

    # Vision Results
    readme = replace_section(
        readme,
        "<!-- VISION_RESULTS_START -->",
        "<!-- VISION_RESULTS_END -->",
        f"""The mean position error across accepted detections was approximately {vision['average_error'] * 100:.2f} cm. The maximum error of {vision['max_error'] * 100:.2f} cm.""")

    with open("readme.md", "w", encoding="utf-8") as file:

        file.write(readme)

def replace_section(text, start_marker, end_marker, new_content):

    start = text.index(start_marker)
    end = text.index(end_marker) + len(end_marker)

    return (
        text[:start]
        + start_marker
        + "\n"
        + new_content
        + "\n"
        + end_marker
        + text[end:]
    )