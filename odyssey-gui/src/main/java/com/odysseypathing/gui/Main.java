package com.odysseypathing.gui;

import static com.odysseypathing.gui.FieldCoordinates.fieldX_MM_TO_PX;
import static com.odysseypathing.gui.FieldCoordinates.fieldX_PX_TO_MM;
import static com.odysseypathing.gui.FieldCoordinates.fieldY_MM_TO_PX;
import static com.odysseypathing.gui.FieldCoordinates.fieldY_PX_TO_MM;

import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.Path;

import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Group;
import javafx.scene.Scene;
import javafx.scene.control.Button;
import javafx.scene.control.ChoiceBox;
import javafx.scene.control.Label;
import javafx.scene.control.TextArea;
import javafx.scene.image.Image;
import javafx.scene.image.ImageView;
import javafx.scene.input.Clipboard;
import javafx.scene.input.ClipboardContent;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Pane;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.shape.Circle;
import javafx.scene.shape.Polyline;
import javafx.scene.text.Text;
import javafx.scene.transform.Scale;
import javafx.stage.Stage;

public class Main extends Application {

    private static final double SIZE = 650; // px, same as FieldCoordinates

    private final PathPoints points = new PathPoints(FieldCoordinates.totalMM,
            new Vector2d(500, 500), new Vector2d(500, 1300),
            new Vector2d(500, 2000), new Vector2d(500, 2700));
    private Path path;

    private final Group controlLines = new Group();
    private final Polyline curveLine = new Polyline();
    private final Group handles = new Group();
    private final Group distances = new Group();
    private final Circle hoverDot = new Circle(5, Color.WHITE);
    private final Text hoverText = new Text();
    private final TextArea code = new TextArea();
    private final ChoiceBox<String> facing = new ChoiceBox<>();
    private final Button removeCurve = new Button("Remove curve");

    @Override
    public void start(Stage stage) {
        ImageView fieldImage = new ImageView(new Image(getClass().getResourceAsStream("/field.png")));
        fieldImage.setFitWidth(SIZE);
        fieldImage.setFitHeight(SIZE);
        curveLine.setStroke(Color.YELLOW);
        curveLine.setStrokeWidth(3);
        hoverText.setFill(Color.WHITE);
        distances.setMouseTransparent(true);
        hoverDot.setMouseTransparent(true);
        hoverText.setMouseTransparent(true);

        Group field = new Group(fieldImage, controlLines, curveLine, distances, hoverDot, hoverText, handles);
        field.setOnMouseMoved(e -> showDistanceAt(e.getX(), e.getY()));
        Pane fieldPane = new Pane(field);
        fieldPane.setPrefSize(SIZE, SIZE);
        fieldPane.setMinSize(0, 0);

        // grow and shrink the field with the window
        Scale scale = new Scale();
        field.getTransforms().add(scale);
        Runnable fit = () -> {
            double s = Math.min(fieldPane.getWidth(), fieldPane.getHeight()) / SIZE;
            scale.setX(s);
            scale.setY(s);
            field.setLayoutX((fieldPane.getWidth() - SIZE * s) / 2);
        };
        fieldPane.widthProperty().addListener(o -> fit.run());
        fieldPane.heightProperty().addListener(o -> fit.run());

        BorderPane root = new BorderPane(fieldPane);
        root.setBottom(createCodeBar());
        createHandles();
        drawPath();

        stage.setScene(new Scene(root));
        stage.setTitle("Odyssey Path Editor");
        stage.show();
    }

    private HBox createCodeBar() {
        code.setEditable(false);
        code.setPrefRowCount(5);
        code.setStyle("-fx-font-family: monospace; -fx-font-size: 11px;");
        HBox.setHgrow(code, Priority.ALWAYS);

        facing.getItems().addAll("right", "up", "left", "down"); // 90 degrees apart, counterclockwise
        facing.getSelectionModel().select(0);
        facing.setOnAction(e -> drawPath());

        Button copy = new Button("Copy code");
        copy.setOnAction(e -> {
            ClipboardContent content = new ClipboardContent();
            content.putString(code.getText());
            Clipboard.getSystemClipboard().setContent(content);
        });

        Button addCurve = new Button("Add curve");
        addCurve.setOnAction(e -> {
            points.addCurve();
            createHandles();
            drawPath();
        });
        removeCurve.setOnAction(e -> {
            points.removeCurve();
            createHandles();
            drawPath();
        });
        for (Button button : new Button[] {addCurve, removeCurve, copy}) button.setMaxWidth(Double.MAX_VALUE);

        VBox buttons = new VBox(6, new Label("Robot starts facing"), facing, addCurve, removeCurve, copy);
        buttons.setMinWidth(130);
        HBox bar = new HBox(10, code, buttons);
        bar.setPadding(new Insets(10));
        return bar;
    }

    private void createHandles() {
        handles.getChildren().clear();
        int last = points.size() - 1;
        for (int i = 0; i <= last; i++) {
            Color color = i == 0 ? Color.LIMEGREEN : i == last ? Color.RED
                    : PathPoints.isOnPath(i) ? Color.ORANGE : Color.DODGERBLUE;
            handles.getChildren().add(createHandle(i, color));
        }
        removeCurve.setDisable(points.getCurveCount() == 1);
    }

    private Circle createHandle(int index, Color color) {
        Circle circle = new Circle(PathPoints.isOnPath(index) ? 8 : 6, color);

        final double[] dragDelta = new double[2];

        circle.setOnMousePressed(e -> {
            dragDelta[0] = circle.getCenterX() - e.getX();
            dragDelta[1] = circle.getCenterY() - e.getY();
            points.grab();
        });

        circle.setOnMouseDragged(e -> {
            points.move(index, new Vector2d(
                    fieldX_PX_TO_MM(e.getX() + dragDelta[0]),
                    fieldY_PX_TO_MM(e.getY() + dragDelta[1])));
            drawPath();
        });

        return circle;
    }

    private void drawPath() {
        path = points.getPath();
        hoverDot.setVisible(false);
        hoverText.setVisible(false);

        for (int i = 0; i < points.size(); i++) {
            Circle handle = (Circle) handles.getChildren().get(i);
            handle.setCenterX(fieldX_MM_TO_PX(points.get(i).getX()));
            handle.setCenterY(fieldY_MM_TO_PX(points.get(i).getY()));
        }

        controlLines.getChildren().clear();
        curveLine.getPoints().clear();
        distances.getChildren().clear();
        double distance = 0;
        for (int c = 0; c < points.getCurveCount(); c++) {
            for (int i = 3 * c; i < 3 * c + 3; i += 2) { // from the ends of the curve to their controls
                Polyline line = new Polyline();
                addPoint(line, points.get(i));
                addPoint(line, points.get(i + 1));
                line.setStroke(Color.LIGHTGRAY);
                controlLines.getChildren().add(line);
            }
            BezierCurve curve = points.getCurve(c);
            for (int i = 0; i <= 200; i++) addPoint(curveLine, curve.getPoint(i / 200.0));

            distance += curve.getLength(1);
            Text text = new Text();
            text.setFill(Color.WHITE);
            putText(text, points.get(3 * c + 3), distance);
            distances.getChildren().add(text);
        }

        code.setText(PathCode.of(points, facing.getSelectionModel().getSelectedIndex() * Math.PI / 2));
    }

    // the number to use in plan.at()
    private void showDistanceAt(double x, double y) {
        double distance = path.getDistanceOnPath(new Vector2d(fieldX_PX_TO_MM(x), fieldY_PX_TO_MM(y)));
        Vector2d closest = path.getPointOnPath(distance).getPosition();
        hoverDot.setCenterX(fieldX_MM_TO_PX(closest.getX()));
        hoverDot.setCenterY(fieldY_MM_TO_PX(closest.getY()));
        boolean near = Math.hypot(hoverDot.getCenterX() - x, hoverDot.getCenterY() - y) < 12;
        hoverDot.setVisible(near);
        hoverText.setVisible(near);
        putText(hoverText, closest, distance);
    }

    private static void putText(Text text, Vector2d at, double distance) {
        text.setText(Math.round(distance) + " mm");
        double x = fieldX_MM_TO_PX(at.getX());
        double width = text.getLayoutBounds().getWidth();
        text.setX(x + 14 + width > SIZE ? x - 14 - width : x + 14);
        text.setY(Math.max(12, fieldY_MM_TO_PX(at.getY()) - 6));
    }

    private static void addPoint(Polyline line, Vector2d p) {
        line.getPoints().addAll(fieldX_MM_TO_PX(p.getX()), fieldY_MM_TO_PX(p.getY()));
    }

    public static void main(String[] args) {
        launch(args);
    }
}
