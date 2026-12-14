from setuptools import setup

name = "perception_alerts"

setup(
    name=name,
    version="0.1.0",
    packages=[name],
    package_data={name: ["index.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/config", ["config/targets.yaml", "config/drone.yaml",
                                     "config/drone_inspection.yaml",
                                     "config/drone_real.yaml"]),
        ("share/" + name + "/launch", ["launch/patrol.launch.py",
                                     "launch/real.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Léa Modesto",
    maintainer_email="nThArOs@users.noreply.github.com",
    description="Alertes de drones validées par un humain sur une plateforme web.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "alert_node = perception_alerts.alert_node:main",
            "patrol_node = perception_alerts.patrol_node:main",
            "platform_server = perception_alerts.platform_server:main",
        ]
    },
)
