#include "scenepanel.h"

#include "pcv/core/document.h"
#include "pcv/platform/theme.h"
#include "src/widgets/colorpalette.h"
#include "src/widgets/icons.h"
#include "src/widgets/uihelpers.h"

#include <QContextMenuEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QMenu>
#include <QMouseEvent>
#include <QPointer>
#include <QScrollArea>
#include <QScrollBar>
#include <QToolButton>
#include <QVBoxLayout>

namespace pcv::ui {

namespace {

class LayerCard : public QFrame {
public:
    explicit LayerCard(QWidget* parent = nullptr)
        : QFrame(parent)
    {
        setObjectName(QStringLiteral("layerCard"));
        setFrameShape(QFrame::NoFrame);
        setCursor(Qt::PointingHandCursor);
        setMinimumHeight(56);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    }

    std::function<void()> onClicked;
    std::function<void()> onDoubleClicked;
    std::function<void(const QPoint&)> onMenuRequested;

protected:
    void mousePressEvent(QMouseEvent* event) override
    {
        if (event->button() == Qt::LeftButton) {
            if (onClicked) {
                onClicked();
            }
            event->accept();
            return;
        }
        if (event->button() == Qt::RightButton) {
            if (onMenuRequested) {
                onMenuRequested(event->globalPosition().toPoint());
            }
            event->accept();
            return;
        }
        QFrame::mousePressEvent(event);
    }

    void mouseDoubleClickEvent(QMouseEvent* event) override
    {
        if (event->button() == Qt::LeftButton) {
            if (onDoubleClicked) {
                onDoubleClicked();
            }
            event->accept();
            return;
        }
        QFrame::mouseDoubleClickEvent(event);
    }

    void contextMenuEvent(QContextMenuEvent* event) override
    {
        if (onMenuRequested) {
            onMenuRequested(event->globalPos());
            event->accept();
            return;
        }
        QFrame::contextMenuEvent(event);
    }
};

} // namespace

struct ScenePanel::Private {
    ScenePanel* q = nullptr;
    QPointer<pcv::Document> document;
    QList<QMetaObject::Connection> docConnections;
    QScrollArea* scroll = nullptr;
    QWidget* content = nullptr;
    QVBoxLayout* contentLayout = nullptr;
    QLabel* summaryLabel = nullptr;
    QToolButton* openButton = nullptr;
    QMap<pcv::LayerId, LayerCard*> cards;

    const pcv::Layer* activeLayer() const
    {
        if (!document) {
            return nullptr;
        }
        return document->layer(document->activeLayerId());
    }

    void applyThemeStyle()
    {
        const auto& tm = pcv::platform::ThemeManager::instance();
        const QColor panel = tm.color(QStringLiteral("panel"));
        const QColor surface = tm.color(QStringLiteral("surface"));
        const QColor border = tm.color(QStringLiteral("border"));
        const QColor accent = tm.color(QStringLiteral("accent"));
        const QString css = QStringLiteral(
            "QWidget#scenePanel { background-color: %1; }"
            "QScrollArea#sceneScroll { background: transparent; border: none; }"
            "QFrame#layerCard { background-color: %1; border: 1px solid %2; border-radius: 10px; }"
            "QFrame#layerCard:hover { border-color: %3; }"
            "QFrame#layerCard[active=\"true\"] { background-color: %4; border: 1px solid %3; }"
            "QLabel#sceneEmptyLabel { color: %5; }")
            .arg(panel.name(), border.name(), accent.name(), surface.name(),
                 tm.color(QStringLiteral("textMuted")).name());
        q->setStyleSheet(css);
        if (openButton) {
            openButton->setIcon(uiIcon(QStringLiteral("open")));
        }
        for (auto it = cards.begin(); it != cards.end(); ++it) {
            repolish(it.value());
        }
    }

    void updateActiveStates()
    {
        const pcv::LayerId active = document ? document->activeLayerId() : pcv::kInvalidLayerId;
        for (auto it = cards.begin(); it != cards.end(); ++it) {
            const bool isActive = (it.key() == active);
            if (it.value()->property("active").toBool() != isActive) {
                it.value()->setProperty("active", isActive);
                repolish(it.value());
            }
        }
        updateSummary();
    }

    void updateSummary()
    {
        if (!summaryLabel) {
            return;
        }
        if (!document) {
            summaryLabel->setText(tr("总点数 0 / 可见点数 0"));
            return;
        }
        summaryLabel->setText(tr("总点数 %1 / 可见点数 %2")
                                  .arg(formatCount(static_cast<quint64>(document->totalPointCount())),
                                       formatCount(static_cast<quint64>(document->visiblePointCount()))));
    }

    void rebuild()
    {
        if (!scroll || !contentLayout) {
            return;
        }
        const int previousScroll = scroll->verticalScrollBar() ? scroll->verticalScrollBar()->value() : 0;
        cards.clear();
        clearLayout(contentLayout);

        if (!document || document->layerCount() == 0) {
            auto* empty = new QLabel(tr("暂无图层\n点击右上角“打开”按钮加载点云文件"), content);
            empty->setObjectName(QStringLiteral("sceneEmptyLabel"));
            empty->setAlignment(Qt::AlignCenter);
            empty->setWordWrap(true);
            empty->setMinimumHeight(140);
            contentLayout->addWidget(empty);
            contentLayout->addStretch(1);
        } else {
            const pcv::LayerId activeId = document->activeLayerId();
            const QList<pcv::LayerId> ids = document->layerIds();
            for (pcv::LayerId id : ids) {
                const pcv::Layer* layer = document->layer(id);
                if (!layer) {
                    continue;
                }
                LayerCard* card = buildCard(id, *layer, id == activeId);
                cards.insert(id, card);
                contentLayout->addWidget(card);
            }
            contentLayout->addStretch(1);
        }
        updateSummary();
        if (scroll->verticalScrollBar()) {
            scroll->verticalScrollBar()->setValue(previousScroll);
        }
    }

    LayerCard* buildCard(pcv::LayerId id, const pcv::Layer& layer, bool active)
    {
        auto* card = new LayerCard(content);
        card->setProperty("layerId", static_cast<qulonglong>(id));
        card->setProperty("active", active);
        card->setToolTip(tr("%1\n类型：%2\n点数：%3").arg(layer.name, layerKindDisplayName(layer.kind),
                                                        formatCount(static_cast<quint64>(layer.pointCount()))));

        auto* layout = new QHBoxLayout(card);
        layout->setContentsMargins(10, 8, 10, 8);
        layout->setSpacing(8);

        auto* eye = new QToolButton(card);
        eye->setObjectName(QStringLiteral("layerEyeButton"));
        eye->setProperty("layerId", static_cast<qulonglong>(id));
        eye->setFixedSize(30, 28);
        eye->setCursor(Qt::PointingHandCursor);
        eye->setIcon(layer.visible ? uiIcon(QStringLiteral("visible")) : uiIcon(QStringLiteral("hidden")));
        eye->setIconSize(QSize(18, 18));
        eye->setToolTip(layer.visible ? tr("隐藏图层") : tr("显示图层"));
        layout->addWidget(eye, 0, Qt::AlignVCenter);
        connect(eye, &QToolButton::clicked, q, [this, id]() {
            if (!document) {
                return;
            }
            if (const pcv::Layer* l = document->layer(id)) {
                document->setLayerVisible(id, !l->visible);
            }
        });

        auto* swatch = new QLabel(card);
        swatch->setObjectName(QStringLiteral("layerColorSwatch"));
        swatch->setFixedSize(14, 14);
        swatch->setAttribute(Qt::WA_TransparentForMouseEvents, true);
        applyColorSwatch(swatch, layerIndicatorColor(layer));
        layout->addWidget(swatch, 0, Qt::AlignVCenter);

        auto* textLayout = new QVBoxLayout();
        textLayout->setContentsMargins(0, 0, 0, 0);
        textLayout->setSpacing(2);

        auto* nameLabel = new QLabel(layer.name, card);
        nameLabel->setObjectName(QStringLiteral("layerNameLabel"));
        nameLabel->setToolTip(layer.name);
        nameLabel->setWordWrap(false);
        nameLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        nameLabel->setAttribute(Qt::WA_TransparentForMouseEvents, true);
        QFont boldFont = nameLabel->font();
        boldFont.setBold(true);
        nameLabel->setFont(boldFont);
        textLayout->addWidget(nameLabel);

        auto* metaLabel = new QLabel(
            tr("%1 · %2 点").arg(layerKindDisplayName(layer.kind),
                                 formatCount(static_cast<quint64>(layer.pointCount()))),
            card);
        metaLabel->setObjectName(QStringLiteral("layerMetaLabel"));
        metaLabel->setProperty("role", QStringLiteral("subtitle"));
        metaLabel->setAttribute(Qt::WA_TransparentForMouseEvents, true);
        textLayout->addWidget(metaLabel);
        layout->addLayout(textLayout, 1);

        card->onClicked = [this, id]() {
            if (document) {
                document->setActiveLayer(id);
            }
        };
        card->onDoubleClicked = [this, id]() { renameLayer(id); };
        card->onMenuRequested = [this, id](const QPoint& globalPos) { showContextMenu(id, globalPos); };
        return card;
    }

    void renameLayer(pcv::LayerId id)
    {
        if (!document) {
            return;
        }
        const pcv::Layer* layer = document->layer(id);
        if (!layer) {
            return;
        }
        bool ok = false;
        const QString current = layer->name;
        const QString text = QInputDialog::getText(q, tr("重命名图层"), tr("图层名称："), QLineEdit::Normal,
                                                   current, &ok);
        if (!ok) {
            return;
        }
        const QString trimmed = text.trimmed();
        if (!trimmed.isEmpty() && trimmed != current) {
            document->renameLayer(id, trimmed);
        }
    }

    void showContextMenu(pcv::LayerId id, const QPoint& globalPos)
    {
        if (!document) {
            return;
        }
        const pcv::Layer* layer = document->layer(id);
        if (!layer) {
            return;
        }
        QMenu menu(q);
        QAction* rename = menu.addAction(uiIcon(QStringLiteral("rename")), tr("重命名"));
        QAction* duplicate = menu.addAction(uiIcon(QStringLiteral("copy")), tr("复制"));
        QAction* exportAct = menu.addAction(uiIcon(QStringLiteral("export")), tr("导出…"));
        QAction* fit = menu.addAction(uiIcon(QStringLiteral("fit")), tr("适应视图"));
        menu.addSeparator();
        QAction* remove = menu.addAction(uiIcon(QStringLiteral("delete")), tr("删除图层"));
        QAction* chosen = menu.exec(globalPos);
        if (!chosen) {
            return;
        }
        if (chosen == rename) {
            renameLayer(id);
        } else if (chosen == duplicate) {
            document->duplicateLayer(id);
        } else if (chosen == exportAct) {
            emit q->exportLayerRequested(id);
        } else if (chosen == fit) {
            emit q->fitLayerRequested(id);
        } else if (chosen == remove) {
            document->removeLayer(id);
        }
    }
};

ScenePanel::ScenePanel(QWidget* parent)
    : QWidget(parent)
    , d(std::make_unique<Private>())
{
    d->q = this;
    ensureUiResources();
    setObjectName(QStringLiteral("scenePanel"));
    setMinimumWidth(220);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    auto* header = new QWidget(this);
    header->setObjectName(QStringLiteral("sceneHeader"));
    auto* headerLayout = new QHBoxLayout(header);
    headerLayout->setContentsMargins(12, 10, 8, 6);
    headerLayout->setSpacing(6);
    auto* title = new QLabel(tr("场景"), header);
    title->setObjectName(QStringLiteral("sceneTitleLabel"));
    title->setProperty("role", QStringLiteral("section"));
    headerLayout->addWidget(title);
    headerLayout->addStretch(1);

    d->openButton = new QToolButton(header);
    d->openButton->setObjectName(QStringLiteral("sceneOpenButton"));
    d->openButton->setIcon(uiIcon(QStringLiteral("open")));
    d->openButton->setIconSize(QSize(18, 18));
    d->openButton->setToolTip(tr("打开点云文件"));
    d->openButton->setCursor(Qt::PointingHandCursor);
    d->openButton->setFixedSize(32, 30);
    headerLayout->addWidget(d->openButton);
    root->addWidget(header);

    d->scroll = new QScrollArea(this);
    d->scroll->setObjectName(QStringLiteral("sceneScroll"));
    d->scroll->setWidgetResizable(true);
    d->scroll->setFrameShape(QFrame::NoFrame);
    d->scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    d->scroll->setStyleSheet(QStringLiteral("QScrollArea { background: transparent; border: none; }"));
    d->content = new QWidget(d->scroll);
    d->content->setObjectName(QStringLiteral("sceneListContent"));
    d->content->setStyleSheet(QStringLiteral("QWidget#sceneListContent { background: transparent; }"));
    d->contentLayout = new QVBoxLayout(d->content);
    d->contentLayout->setContentsMargins(10, 4, 10, 8);
    d->contentLayout->setSpacing(8);
    d->scroll->setWidget(d->content);
    root->addWidget(d->scroll, 1);

    auto* footer = new QWidget(this);
    footer->setObjectName(QStringLiteral("sceneFooter"));
    auto* footerLayout = new QHBoxLayout(footer);
    footerLayout->setContentsMargins(12, 6, 12, 10);
    d->summaryLabel = new QLabel(tr("总点数 0 / 可见点数 0"), footer);
    d->summaryLabel->setObjectName(QStringLiteral("sceneSummaryLabel"));
    d->summaryLabel->setProperty("role", QStringLiteral("subtitle"));
    footerLayout->addWidget(d->summaryLabel);
    footerLayout->addStretch(1);
    root->addWidget(footer);

    connect(d->openButton, &QToolButton::clicked, this, [this]() { emit openFileRequested(); });
    connect(&pcv::platform::ThemeManager::instance(), &pcv::platform::ThemeManager::themeChanged, this,
            [this](pcv::platform::ThemeMode) {
                d->applyThemeStyle();
                d->rebuild();
            });

    d->applyThemeStyle();
    d->rebuild();
}

ScenePanel::~ScenePanel() = default;

void ScenePanel::setDocument(pcv::Document* document)
{
    for (const auto& c : d->docConnections) {
        QObject::disconnect(c);
    }
    d->docConnections.clear();
    d->document = document;
    if (document) {
        d->docConnections << connect(document, &pcv::Document::layerAdded, this,
                                     [this](pcv::LayerId) { d->rebuild(); });
        d->docConnections << connect(document, &pcv::Document::layerRemoved, this,
                                     [this](pcv::LayerId) { d->rebuild(); });
        d->docConnections << connect(document, &pcv::Document::layerChanged, this,
                                     [this](pcv::LayerId, pcv::LayerChangeFlags flags) {
                                         if (flags & (pcv::LayerChange::Metadata | pcv::LayerChange::Visibility |
                                                      pcv::LayerChange::Color | pcv::LayerChange::Geometry)) {
                                             d->rebuild();
                                         } else {
                                             d->updateSummary();
                                         }
                                     });
        d->docConnections << connect(document, &pcv::Document::activeLayerChanged, this,
                                     [this](pcv::LayerId) { d->updateActiveStates(); });
    }
    d->rebuild();
}

pcv::Document* ScenePanel::document() const
{
    return d->document.data();
}

void ScenePanel::refresh()
{
    d->updateActiveStates();
    d->rebuild();
}

} // namespace pcv::ui
