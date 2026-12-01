from sklearn import datasets
import matplotlib.pyplot as plt
import numpy as np

def load_and_split_data(percent_train_data):
    digits = datasets.load_digits()

    num_images = digits.images.shape[0]
    num_train_images = int(num_images*percent_train_data)
    print(num_train_images)

    train_images = digits.images[:num_train_images]
    train_labels = digits.target[:num_train_images]
    test_images = digits.images[num_train_images:]
    test_labels = digits.target[num_train_images:]

    return train_images, train_labels, test_images, test_labels

def plot_digit(image_of_digit, label_of_digit):
    plt.figure(1,figsize=(3,3))
    plt.imshow(image_of_digit, cmap=plt.cm.gray_r, interpolation="nearest")
    plt.title(label_of_digit)
    print(image_of_digit)
    print()
    plt.show()

def plot_digits(images, labels, num_to_plot):
    for i in range(num_to_plot):
        plot_digit(images[i], labels[i])



class NearestNeighbor:
    def __init__(self):
        pass

    def train(self, X, y):
        self.Xtr = X
        self.ytr = y

    def predict(self, X):
        num_train = self.Xtr.shape[0]
        Ypred = -1
        min_dist = 999999999999
        for i in range(num_train):
            distance = np.sum(np.abs(self.Xtr[i] - X))
            if distance < min_dist:
                Ypred = self.ytr[i]
                min_dist = distance
        return Ypred

def test_classifier(knn,test_images,test_labels):
    num_correct = 0
    num_tests = len(test_labels)
    for i in range(num_tests):
        predicted_label = knn.predict(test_images)
        if abs(test_labels[i] - predicted_label) < 0.1:
            num_correct += 1
    print("Percent", num_correct/num_tests)


percent_train_data = 0.9
train_images, train_labels, test_images, test_labels = load_and_split_data(percent_train_data)
plot_digits(test_images, test_labels, 5)
knn = NearestNeighbor()
knn.train(train_images, train_labels)      
test_classifier(knn, test_images, test_labels)  

