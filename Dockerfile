FROM python:3.12-slim
WORKDIR /app
COPY python/ python/
RUN pip install --no-cache-dir "./python[tools,can]"
COPY services/ services/
COPY tools/ tools/
ENV ACTULINK_DB=/data/testdata.db
EXPOSE 8000 8080 50051
CMD ["uvicorn", "services.testdata.api:app", "--host", "0.0.0.0", "--port", "8000"]
