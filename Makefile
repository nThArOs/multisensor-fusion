# Raccourcis de développement
.PHONY: core test demo inspection bench docker up headless dev format clean

BUILD ?= build/core

core:            ## Compile la bibliothèque perception_core (CUDA auto-détecté)
	cmake -S src/perception_core -B $(BUILD) -DCMAKE_BUILD_TYPE=Release
	cmake --build $(BUILD) -j

test: core       ## Tests unitaires + intégration
	ctest --test-dir $(BUILD) --output-on-failure

demo: core       ## Compare les combinaisons de capteurs (sans ROS)
	$(BUILD)/fusion_demo 10

inspection: core ## Vol d'inspection simulé en boucle fermée (sans ROS)
	$(BUILD)/inspection_sim

bench: core      ## Prétraitement lidar CPU vs CUDA
	$(BUILD)/bench_preprocess 131072 50

docker:          ## Construit les images runtime et dev
	docker compose build

up:              ## Démo Gazebo + RViz (X11)
	xhost +local:docker && docker compose up demo

headless:        ## Démo sans affichage
	docker compose up headless

dev:             ## Shell de développement dans le conteneur
	docker compose run --rm dev

format:          ## Formate le code C++/CUDA
	find src -regex '.*\.\(cpp\|hpp\|cu\|cuh\)' | xargs clang-format -i

clean:
	rm -rf build install log
