# Автопроверка лаб 14 и 15

- CI (`.github/workflows/lab-check.yml`): комплектность, метрики и отзыв LLM на отчёт в комментариях PR. Без оценки. Нужен секрет `ANTHROPIC_API_KEY` или `GEMINI_API_KEY`.
- Отзыв (`review.py`): первая сдача всегда на доработку, дальше принимается, если замечания исправлены. Неизменённый отчёт не перепроверяется. Длина комментария — `review.json`.
- Локально у преподавателя: LLM-ревью и черновик оценки, результат в `grades/` (в `.gitignore`: репозиторий публичный).

```bash
pip install numpy anthropic
export ANTHROPIC_API_KEY=...         # или GEMINI_API_KEY; без ключа отчёт оценивается вручную
python autograder/grade.py draft 12  # номер PR; итог в grades/grades.csv, столбец final заполняете вы
```

Модель: если задан `ANTHROPIC_API_KEY`, используется Claude (`claude-sonnet-5-6`, другую задаёт `CLAUDE_MODEL`, в CI это variable репозитория), иначе Gemini.

Баллы и список обязательных файлов — `labs.json`, пороги метрик — `check.py`. Совпадающие логи и `.qrs` у разных студентов отмечаются в столбце `copies`.

Если Actions не запускаются, ту же проверку с комментариями в PR можно запустить у себя (комментарии будут от вашего имени):

```bash
python autograder/grade.py ci 12
```

Тесты: `python -m unittest discover autograder`
