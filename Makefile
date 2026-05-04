.PHONY: build up down logs shell test clean rebuild

build:
	docker compose build

up:
	docker compose up -d
	@echo ""
	@echo "=== cellctrl is up ==="
	@echo "REST API:  http://localhost:8080/docs"
	@echo "Logs:      make logs"

down:
	docker compose down

logs:
	docker compose logs -f cellctrl

shell:
	docker compose exec cellctrl bash

test:
	@echo "=== Health ==="
	@curl -s http://localhost:8080/api/v1/health | python3 -m json.tool || echo "API not reachable"
	@echo ""
	@echo "=== Cycle snapshot ==="
	@curl -s http://localhost:8080/api/v1/cycle/snapshot | python3 -m json.tool

clean:
	docker compose down -v
	docker rmi cellctrl/base:latest 2>/dev/null || true

rebuild: clean build up

build-all: build
